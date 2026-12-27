// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Interface to the lifting line simulation, with one class per simulation mode:
//! `SimulationSteady` for steady-state solutions, and `SimulationDynamic` for time-domain
//! simulations. The methods that are the same in both modes are generated for both classes by the
//! `simulation_class` macro.

use pyo3::prelude::*;
use crate::error::to_py_err;
use pyo3::types::PyBytes;

use stormbird::lifting_line::simulation::Simulation as SimulationRust;
use stormbird::common_utils::simulation_mode::{Steady, Dynamic};
use stormath::spatial_vector::SpatialVector;
use stormath::frame::{FrameVector, RigidBodyVelocity};
use stormbird::common_utils::motion::{BodyVelocityInput, MotionInput, PoseInput, VelocityInput};
use pyo3::exceptions::PyValueError;
use stormath::rotation::RotationType;
use stormbird::wind::inflow_corrections::InflowCorrections;
use stormbird::lifting_line::singularity_elements::symmetry_condition::SymmetryCondition;

use crate::result_structs::SimulationResult;

use crate::line_force_model::LineForceModel;
use crate::span_varying_internal_state;

/// Defines a Python class for the lifting line simulation in one simulation mode, with the
/// methods that are shared by both modes, and the methods given for that mode.
///
/// PyO3 allows only one `#[pymethods]` block per class (without the `multiple-pymethods`
/// feature), so the shared methods and the mode-specific methods are generated in the same block.
macro_rules! simulation_class {
    (
        $(#[$class_attribute:meta])*
        $name:ident, $mode:ty,
        { $($mode_methods:tt)* }
    ) => {
        $(#[$class_attribute])*
        #[pyclass]
        pub struct $name {
            data: SimulationRust<$mode>
        }

        #[pymethods]
        impl $name {
            #[new]
            pub fn new(setup_string: String) -> PyResult<Self> {
                let data = SimulationRust::<$mode>::new_from_string(&setup_string).map_err(
                    |e| to_py_err("Failed to create simulation from string", e)
                )?;

                Ok(Self { data })
            }

            #[getter]
            pub fn line_force_model(&self) -> LineForceModel {
                LineForceModel { data: self.data.line_force_model.clone() }
            }

            #[pyo3(signature=(setup_string = None))]
            /// Sets the inflow corrections of the simulation, from a JSON string with the same format as
            /// the inflow corrections in a wind environment. None removes the corrections.
            ///
            /// The corrections are applied to the felt freestream velocity at the control points, in
            /// body axes, in every following time step. The complete sail model sets them from its wind
            /// environment, so this method is only needed for a simulation used directly.
            pub fn set_inflow_corrections(&mut self, setup_string: Option<String>) -> PyResult<()> {
                let inflow_corrections = match setup_string {
                    Some(setup_string) => {
                        let inflow_corrections: InflowCorrections = serde_json::from_str(&setup_string)
                            .map_err(|e| to_py_err("Failed to read the inflow corrections", e.into()))?;

                        inflow_corrections.check().map_err(
                            |e| to_py_err("Invalid inflow corrections", e)
                        )?;

                        Some(inflow_corrections)
                    },
                    None => None
                };

                self.data.line_force_model.inflow_corrections = inflow_corrections;

                Ok(())
            }

            pub fn set_local_wing_angles(&mut self, local_wing_angles: Vec<f64>) {
                assert!(
                    local_wing_angles.len() == self.data.line_force_model.local_wing_angles.len(),
                    "The number of wing angles must match the number of wings in the simulation."
                );

                self.data.line_force_model.set_local_wing_angles(&local_wing_angles);
            }

            pub fn internal_state(&self) -> Vec<f64> {
                self.data.line_force_model.internal_state_representative_values()
            }

            pub fn set_internal_state(&mut self, internal_state: Vec<f64>) {
                self.data.line_force_model.set_internal_state(&internal_state);
            }

            /// Sets an internal state for a wing that is linearly interpolated between non-dimensional
            /// span locations, running from -0.5 to 0.5.
            pub fn set_internal_state_linear(
                &mut self,
                wing_index: usize,
                locations: Vec<f64>,
                values: Vec<f64>
            ) -> PyResult<()> {
                span_varying_internal_state::set_internal_state_linear(
                    &mut self.data.line_force_model, wing_index, locations, values
                )
            }

            /// Sets an internal state for a wing that is constant within zones along the span. The zones
            /// are defined by their boundaries, given as non-dimensional span locations, with one more
            /// boundary than values.
            pub fn set_internal_state_piecewise_constant(
                &mut self,
                wing_index: usize,
                boundaries: Vec<f64>,
                values: Vec<f64>
            ) -> PyResult<()> {
                span_varying_internal_state::set_internal_state_piecewise_constant(
                    &mut self.data.line_force_model, wing_index, boundaries, values
                )
            }

            pub fn get_freestream_velocity_points(&self) -> Vec<[f64; 3]> {
                let rust_vec = self.data.get_freestream_velocity_points();

                rust_vec.iter().map(
                    |v| [v[0], v[1], v[2]]
                ).collect()
            }

            /// Return the current wake as VTK PolyData bytes, ready to be fed into pyvista for
            /// visualization, or written to a file, without any automatic export in the simulation.
            ///
            /// Works for both dynamic and quasi-steady wakes. A dynamic wake is exported as one quad per
            /// panel, while a quasi-steady wake is exported as one polygon per horseshoe vortex. The
            /// strength and viscous core length are included as cell data.
            ///
            /// The `binary` switch selects between the ASCII and BINARY variants of the VTK legacy
            /// format. The returned `bytes` can be read straight into a mesh, e.g. with pyvista:
            ///
            ///     import vtk
            ///     import pyvista as pv
            ///
            ///     data = simulation.wake_as_vtk(binary=True)
            ///     reader = vtk.vtkPolyDataReader()
            ///     reader.ReadFromInputStringOn()
            ///     reader.SetBinaryInputString(data, len(data))  # use SetInputString for ASCII
            ///     reader.ReadAllScalarsOn()
            ///     reader.Update()
            ///     mesh = pv.wrap(reader.GetOutput())
            ///
            /// Or written to a file that can be opened in, for instance, ParaView:
            ///
            ///     with open("wake.vtk", "wb") as f:
            ///         f.write(simulation.wake_as_vtk(binary=True))
            #[pyo3(signature=(binary=true))]
            pub fn wake_as_vtk<'py>(
                &self,
                py: Python<'py>,
                binary: bool,
            ) -> Bound<'py, PyBytes> {
                PyBytes::new(py, &self.data.wake_as_vtk(binary))
            }

            /// Deprecated: use `wake_as_vtk`, which works for both dynamic and quasi-steady wakes. Kept
            /// for backwards compatibility.
            #[pyo3(signature=(binary=true))]
            pub fn dynamic_wake_as_vtk<'py>(
                &self,
                py: Python<'py>,
                binary: bool,
            ) -> PyResult<Bound<'py, PyBytes>> {
                let warning_type = py.get_type::<pyo3::exceptions::PyDeprecationWarning>();

                PyErr::warn(
                    py,
                    &warning_type,
                    c"dynamic_wake_as_vtk is deprecated, use wake_as_vtk instead",
                    1
                )?;

                Ok(self.wake_as_vtk(py, binary))
            }

            #[pyo3(signature=(
                points
            ))]
            pub fn induced_velocities(&self, points: Vec<[f64; 3]>) -> Vec<[f64; 3]> {
                let rust_points: Vec<SpatialVector> = points.iter().map(
                    |v| SpatialVector::from(*v)
                ).collect();

                let rust_induced_velocities = self.data.induced_velocities(&rust_points);

                rust_induced_velocities.iter().map(
                    |v| [v[0], v[1], v[2]]
                ).collect()
            }

            /// Replaces the symmetry condition of the wake, from a JSON string with the same format
            /// as the `symmetry_condition` in the wake settings, e.g., `'"Z"'`, `'"NoSymmetry"'` or
            /// `'{"Plane": {"point": {"x": 0, "y": 0, "z": 2}, "normal": {"x": 0, "y": 0, "z": 1}}}'`.
            ///
            /// Can be called at any time, e.g., before each time step when the symmetry plane
            /// changes during a simulation. The condition replaces the old one completely, so a plane
            /// in the world frame stops a plane that followed the body. The plane is placed at the
            /// current pose, and is used from the next solution. The old condition is kept if the new
            /// one is not valid.
            pub fn set_symmetry_condition(&mut self, setup_string: String) -> PyResult<()> {
                let condition: SymmetryCondition = serde_json::from_str(&setup_string)
                    .map_err(|e| to_py_err("Failed to read the symmetry condition", e.into()))?;

                self.data.set_symmetry_condition(condition).map_err(
                    |e| to_py_err("Invalid symmetry condition", e)
                )
            }

            /// The current symmetry plane in the world frame (relative to the reference frame), as a
            /// point on the plane and the unit normal, or None if there is no symmetry.
            pub fn symmetry_plane(&self) -> Option<([f64; 3], [f64; 3])> {
                self.data.symmetry_plane().map(|plane| {
                    let point = plane.point();
                    let normal = plane.normal();

                    ([point[0], point[1], point[2]], [normal[0], normal[1], normal[2]])
                })
            }

            $($mode_methods)*
        }
    };
}

simulation_class!(
    /// The lifting line simulation in the steady mode, for steady-state solutions: the sails are
    /// at a fixed pose, and move with a constant velocity, without any time history. Only
    /// quasi-steady simulation settings can be used.
    SimulationSteady, Steady,
    {
        /// Sets the pose of the sails, which is used by the following solutions. The pose is
        /// given by the translation and the rotation as Euler angles, with the rotation type of
        /// the line force model, and is applied at once.
        pub fn set_pose(&mut self, translation: [f64; 3], rotation: [f64; 3]) {
            let pose = PoseInput::from_euler_angles(
                SpatialVector::from(translation),
                SpatialVector::from(rotation),
                self.data.line_force_model.rotation_type,
            );

            self.data.set_pose(pose);
        }

        /// Solves for a steady-state condition: the sails are at rest relative to the reference
        /// frame, at the current pose, and move with the reference frame velocity. A steady
        /// solution does not depend on earlier calls. The time of the result is zero.
        ///
        /// Args:
        ///     freestream_velocity: the air velocity relative to the ground (the true wind), in
        ///         the global coordinate system, at the points from
        ///         `get_freestream_velocity_points`, i.e., the control points.
        ///     reference_frame_velocity: the velocity of the reference frame, i.e., of the
        ///         sails, relative to the ground, in the global coordinate system, e.g., the
        ///         velocity of a ship. Default zero.
        #[pyo3(signature=(
            *,
            freestream_velocity,
            reference_frame_velocity = [0.0, 0.0, 0.0],
        ))]
        pub fn solve(
            &mut self,
            freestream_velocity: Vec<[f64; 3]>,
            reference_frame_velocity: [f64; 3],
        ) -> PyResult<SimulationResult> {
            let reference_frame_velocity = FrameVector::from_raw(
                SpatialVector::from(reference_frame_velocity)
            );

            let rust_freestream_velocity: Vec<SpatialVector> = freestream_velocity.iter().map(
                |v| SpatialVector::from(*v)
            ).collect();

            Ok(SimulationResult {
                data: self.data.solve(&rust_freestream_velocity, reference_frame_velocity)
            })
        }
    }
);

simulation_class!(
    /// The lifting line simulation in the dynamic mode, for time-domain simulations, with a
    /// quasi-steady or a dynamic wake.
    SimulationDynamic, Dynamic,
    {
        #[pyo3(signature=(
            translation,
            rotation,
            *,
            body_velocity = "static",
            velocity_linear = None,
            velocity_angular = None,
            velocity_in_body_frame = true,
            reference_frame_velocity = None,
        ))]
        /// Sets the motion of the sails for the next time step.
        ///
        /// The pose, i.e., the translation and the rotation angles, is applied at once, so that
        /// `get_freestream_velocity_points` returns the points at the new position. The velocities are
        /// applied in the next call to `do_step`, which also gives the time step for finite
        /// differences. A time step without a call to this method keeps the previous pose, with no
        /// velocity relative to the reference frame. Calling the method more than once before a time
        /// step replaces the earlier values.
        ///
        /// Args:
        ///     translation: the position of the sails, in the global coordinate system.
        ///     rotation: the rotation angles of the sails, in radians. The order of the rotations is
        ///         given by the rotation type of the line force model.
        ///     body_velocity: how the velocity of the sails is found: "static" (no velocity relative
        ///         to the reference frame), "finite_difference" (from the change in the pose since the
        ///         previous time step) or "given" (from `velocity_linear` and `velocity_angular`).
        ///     velocity_linear: the total linear velocity of the sails, including the velocity of the
        ///         reference frame. Required for "given", and not allowed otherwise.
        ///     velocity_angular: the angular velocity vector of the sails. Required for "given", and
        ///         not allowed otherwise.
        ///     velocity_in_body_frame: whether the given velocities are in the body fixed coordinate
        ///         system, e.g., (u, v, w) and (p, q, r) from a ship simulator, or in the global
        ///         coordinate system. Body fixed velocities are converted with the rotation of the
        ///         same call.
        ///     reference_frame_velocity: the velocity of the reference frame, e.g., a constant ship
        ///         velocity. The value persists until it is changed. None keeps the current value.
        pub fn set_motion(
            &mut self,
            translation: [f64; 3],
            rotation: [f64; 3],
            body_velocity: &str,
            velocity_linear: Option<[f64; 3]>,
            velocity_angular: Option<[f64; 3]>,
            velocity_in_body_frame: bool,
            reference_frame_velocity: Option<[f64; 3]>,
        ) -> PyResult<()> {
            let motion = motion_input_from_python(
                translation,
                rotation,
                body_velocity,
                velocity_linear,
                velocity_angular,
                velocity_in_body_frame,
                reference_frame_velocity,
                self.data.line_force_model.rotation_type,
            )?;

            self.data.set_motion(motion).map_err(
                |e| to_py_err("Failed to set the motion", e)
            )
        }

        #[getter]
        /// The current velocity of the reference frame, in the global coordinate system. A new value
        /// given to `set_motion` is only used, and returned, from the next time step.
        pub fn reference_frame_velocity(&self) -> [f64; 3] {
            self.data.reference_frame_velocity().raw().0
        }

        /// Restarts the simulation at the next time step: the wake is built again from the inflow of
        /// that step, the dynamic stall models and the solution of the previous time step are reset,
        /// and the history of the flow velocity starts again. The motion history is kept.
        pub fn restart(&mut self) {
            self.data.restart();
        }

        #[pyo3(signature=(
            *,
            time,
            time_step,
            freestream_velocity,
        ))]
        pub fn do_step(
            &mut self,
            time: f64,
            time_step: f64,
            freestream_velocity: Vec<[f64; 3]>,
        ) -> SimulationResult {

            let rust_freestream_velocity: Vec<SpatialVector> = freestream_velocity.iter().map(
                |v| SpatialVector::from(*v)
            ).collect();

            SimulationResult {
                data: self.data.do_step(
                    time,
                    time_step,
                    &rust_freestream_velocity
                )
            }
        }
    }
);

/// Converts the motion arguments used by the Python interface to a motion input. Shared by the
/// simulation and the complete sail model.
#[allow(clippy::too_many_arguments)]
pub(crate) fn motion_input_from_python(
    translation: [f64; 3],
    rotation: [f64; 3],
    body_velocity: &str,
    velocity_linear: Option<[f64; 3]>,
    velocity_angular: Option<[f64; 3]>,
    velocity_in_body_frame: bool,
    reference_frame_velocity: Option<[f64; 3]>,
    rotation_type: RotationType,
) -> PyResult<MotionInput> {
    let velocities_given = velocity_linear.is_some() || velocity_angular.is_some();

    let body_velocity = match body_velocity {
        "static" | "finite_difference" => {
            if velocities_given {
                return Err(PyValueError::new_err(
                    "velocity_linear and velocity_angular are only used with \
                    body_velocity=\"given\""
                ));
            }

            if body_velocity == "static" {
                BodyVelocityInput::Static
            } else {
                BodyVelocityInput::FiniteDifference
            }
        },
        "given" => {
            let (Some(linear), Some(angular)) = (velocity_linear, velocity_angular) else {
                return Err(PyValueError::new_err(
                    "body_velocity=\"given\" requires both velocity_linear and velocity_angular"
                ));
            };

            let linear = SpatialVector::from(linear);
            let angular = SpatialVector::from(angular);

            BodyVelocityInput::Given(if velocity_in_body_frame {
                VelocityInput::Body(RigidBodyVelocity {
                    linear: FrameVector::from_raw(linear),
                    angular: FrameVector::from_raw(angular),
                })
            } else {
                VelocityInput::World(RigidBodyVelocity {
                    linear: FrameVector::from_raw(linear),
                    angular: FrameVector::from_raw(angular),
                })
            })
        },
        other => return Err(PyValueError::new_err(format!(
            "unknown body_velocity: \"{}\". Use \"static\", \"finite_difference\" or \"given\"",
            other
        )))
    };

    let pose = PoseInput::from_euler_angles(
        SpatialVector::from(translation),
        SpatialVector::from(rotation),
        rotation_type,
    );

    let motion = MotionInput {
        pose,
        body_velocity,
        reference_frame_velocity: reference_frame_velocity.map(
            |velocity| FrameVector::from_raw(SpatialVector::from(velocity))
        ),
    };

    Ok(motion)
}
