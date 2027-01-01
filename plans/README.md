# Work-in-progress plans

Plans for ongoing work, written so that the work can continue across machines and sessions. The plans may be deleted when they are considered completly done, but generally kept while there are still open questions. A list of the current plans are given below.

- [astra_bug_search.md](astra_bug_search.md): prioritized findings from the motion, force,
  dynamic wake, Stormath and dynamic FMU review, with suggested fixes and focused checks.
- [lifting_line_correction_upgrade.md](lifting_line_correction_upgrade.md): self-induced vs
  other-induced velocities in the lifting line wakes, and new wake types for the lifting line
  correction in actuator line simulations, including a dynamic wake with an interface to the CFD
  solvers.
- [motion_rework.md](motion_rework.md): rework of the motion functionality, with a body-frame
  core model, a world frame for the wind, wakes and symmetry plane, a single motion input, and
  motion from changing wing angles. **In principle done** (2026-12-23): only the book, the user's
  review of the decisions and the removal of the reference harness are left.
- [simulation_mode.md](simulation_mode.md): explicit steady and dynamic simulation modes with the
  typestate pattern, one type per mode in the interfaces, and a steady and a dynamic FMU.
  **In principle done** (2026-12-23): only the book and the user's review of the decisions are
  left.
- [symmetry_plane.md](symmetry_plane.md): general symmetry planes (any point and normal), that
  can follow the body or be changed from the outside during a simulation. **Done**
  (2026-12-27).
- [inflow_corrections_rework.md](inflow_corrections_rework.md): the inflow corrections as a
  standalone structure in its own module, giving a smooth 3D correction of a velocity field (also
  at the wake points), with a settable pose for ships in motion, removed from the line force model
  and the wind environment. **Done** (2026-12-28): only the book is
  left.
- [book_v0.15.0_updates.md](book_v0.15.0_updates.md): tracking list of the updates that the book
  needs for version 0.15.0, done after the other work of the version.
- [known_missing_features_and_minor_bugs.md](known_missing_features_and_minor_bugs.md): known
  issues and missing features that are deferred to later versions, with ideas for the fixes.
