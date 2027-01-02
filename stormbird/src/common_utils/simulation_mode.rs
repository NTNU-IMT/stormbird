// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The simulation modes of Stormbird, as marker types for the typestate pattern.
//!
//! Many structures in the library are used both for steady cases and for time-domain simulations.
//! A structure that behaves differently in the two cases takes the mode as a type parameter, e.g.,
//! `Model<M: SimulationMode>`, so that the difference is checked by the compiler:
//!
//! - [`Steady`]: a truly steady case. The result only depends on the current input, and there is
//!   no time, no time step and no history. Calling a steady model twice with the same input gives
//!   the same result.
//! - [`Dynamic`]: a time-domain simulation, i.e., a sequence of time steps where the state from
//!   earlier steps may affect the next. This also covers *quasi-steady* time-domain simulations,
//!   e.g., with a quasi-steady wake together with added mass, a controller with rate limits, or
//!   gusts. The quasi-steady parts are then a choice of model *within* the dynamic mode.
//!
//! The marker types are empty, so they cost nothing at runtime. The mode is known at compile time,
//! and the code is compiled separately for each mode. The [`SimulationMode`] trait is sealed, so
//! [`Steady`] and [`Dynamic`] are the only modes, and code can rely on the two cases being
//! complete.
//!
//! # How the mode is used
//!
//! - **Behaviour that is the same in both modes** goes in a generic `impl<M: SimulationMode>`
//!   block.
//! - **Behaviour that only exists in one mode** goes in a mode-specific `impl` block, e.g.,
//!   `impl Model<Steady>` and `impl Model<Dynamic>`. The two modes can then have different method
//!   names, arguments and receivers, e.g., a steady solve without a time step that takes `&self`,
//!   and a dynamic time step that takes `&mut self`. Calling a method of the wrong mode is a compile
//!   error.
//! - **State that only exists in the dynamic mode**, e.g., time history, is stored in a field of
//!   type [`SimulationMode::DynamicOnly<T>`]. This is `T` in the dynamic mode, and the zero-sized
//!   [`NotUsed`] in the steady mode, so a steady structure has no such state at all. Generic code
//!   creates the value with [`SimulationMode::dynamic_only`], which only builds the state in the
//!   dynamic mode.
//! - **Structures that contain a part with a mode** take the same mode parameter, and pass it on to
//!   the part, so that a steady structure can only contain steady parts.
//! - **Small mode-dependent choices of the library** are associated items of [`SimulationMode`],
//!   e.g., the wake model of the lifting line simulation,
//!   [`LiftingLineWake`](SimulationMode::LiftingLineWake).
//!
//! Structures that behave the same in both modes do not take a mode parameter.
//!
//! # Example
//!
//! A coefficient with a first-order time lag, where the history only exists in the dynamic mode:
//!
//! ```
//! use stormbird::common_utils::simulation_mode::{SimulationMode, Steady, Dynamic};
//!
//! #[derive(Debug, Clone, Default)]
//! struct LagHistory {
//!     previous_output: Option<f64>,
//! }
//!
//! #[derive(Debug, Clone)]
//! struct LaggedCoefficient<M: SimulationMode> {
//!     slope: f64,
//!     time_constant: f64,
//!     history: M::DynamicOnly<LagHistory>,
//! }
//!
//! impl<M: SimulationMode> LaggedCoefficient<M> {
//!     fn new(slope: f64, time_constant: f64) -> Self {
//!         Self { slope, time_constant, history: M::dynamic_only(LagHistory::default) }
//!     }
//!
//!     fn static_value(&self, input: f64) -> f64 {
//!         self.slope * input
//!     }
//! }
//!
//! impl LaggedCoefficient<Steady> {
//!     fn value(&self, input: f64) -> f64 {
//!         self.static_value(input)
//!     }
//! }
//!
//! impl LaggedCoefficient<Dynamic> {
//!     fn step(&mut self, input: f64, time_step: f64) -> f64 {
//!         let target = self.static_value(input);
//!
//!         let output = match self.history.previous_output {
//!             None => target,
//!             Some(previous) => {
//!                 let factor = (-time_step / self.time_constant).exp();
//!
//!                 target + (previous - target) * factor
//!             }
//!         };
//!
//!         self.history.previous_output = Some(output);
//!
//!         output
//!     }
//! }
//!
//! let steady = LaggedCoefficient::<Steady>::new(2.0, 1.0);
//! let mut dynamic = LaggedCoefficient::<Dynamic>::new(2.0, 1.0);
//!
//! assert_eq!(steady.value(1.0), 2.0);
//! assert_eq!(dynamic.step(1.0, 0.1), 2.0);
//! assert!(dynamic.step(0.0, 0.1) > 0.0);
//! ```

use std::fmt::Debug;

use crate::lifting_line::wake::{WakeData, WakeModel, quasi_steady_wake::QuasiSteadyWake};
use crate::lifting_line::solvers::{
    SolverBuilder,
    iterative::{IterativeBuilder, IterativeSolverDefaults},
    linearized::Linearized,
};

mod private {
    /// Seals [`super::SimulationMode`], so that it can only be implemented in this module.
    pub trait Sealed {}
}

/// The simulation mode of a structure. Only implemented by [`Steady`] and [`Dynamic`].
///
/// See the [module documentation](self) for how the mode is used.
pub trait SimulationMode: private::Sealed + Copy + Clone + Debug + Default + PartialEq + 'static {
    /// A value that only exists in the dynamic mode, e.g., time history: [`NotUsed`] in the steady
    /// mode, and `T` in the dynamic mode.
    ///
    /// The value is opaque in code that is generic over the mode, and can only be used in code for
    /// the dynamic mode, where it has the type `T`. It is created with
    /// [`dynamic_only`](SimulationMode::dynamic_only) in generic code.
    type DynamicOnly<T: Clone + Debug>: Clone + Debug;

    /// Creates a value that only exists in the dynamic mode: `make()` in the dynamic mode, and
    /// [`NotUsed`] in the steady mode, where `make` is not called.
    fn dynamic_only<T: Clone + Debug>(make: impl FnOnce() -> T) -> Self::DynamicOnly<T>;

    /// The wake model of the lifting line simulation: only the [`QuasiSteadyWake`] in the steady
    /// mode, as the dynamic wake is found by time stepping, and [`WakeData`] (quasi-steady or
    /// dynamic) in the dynamic mode.
    type LiftingLineWake: WakeModel + Clone + Debug;

    /// The defaults of the iterative lifting line solver, for the fields of an
    /// [`IterativeBuilder`] that are not set: many iterations and a start from the linearized
    /// solution in the steady mode, as a steady solve must reach the final solution in one call,
    /// and few iterations in the dynamic mode, as the solution continues over many time steps.
    ///
    /// The damping factor is low in both modes, as the iterations only converge for a damping
    /// factor below a limit that decreases with the width of the strips relative to the chord.
    /// A damping factor of 0.25 diverges already with about 16 strips on a wing with an aspect
    /// ratio of 2.
    const ITERATIVE_SOLVER_DEFAULTS: IterativeSolverDefaults;

    /// The lifting line solver when the settings do not give one: the linearized solver in the
    /// steady mode, and the iterative solver (with the defaults of the mode) in the dynamic mode.
    fn default_solver() -> SolverBuilder;
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
/// The steady mode: no time, no time step and no history. See the
/// [module documentation](self).
pub struct Steady;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
/// The dynamic mode: a time-domain simulation, where the state from earlier time steps may affect
/// the next. Also used for quasi-steady time-domain simulations. See the
/// [module documentation](self).
pub struct Dynamic;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
/// Placeholder for a value that does not exist in the current mode, i.e., the
/// [`SimulationMode::DynamicOnly`] value in the steady mode. Zero-sized.
pub struct NotUsed;

impl private::Sealed for Steady {}
impl private::Sealed for Dynamic {}

impl SimulationMode for Steady {
    type DynamicOnly<T: Clone + Debug> = NotUsed;

    fn dynamic_only<T: Clone + Debug>(_make: impl FnOnce() -> T) -> NotUsed {
        NotUsed
    }

    type LiftingLineWake = QuasiSteadyWake;

    const ITERATIVE_SOLVER_DEFAULTS: IterativeSolverDefaults = IterativeSolverDefaults {
        max_iterations_per_time_step: 1000,
        damping_factor: 0.04,
        start_with_linearized_solution: true,
    };

    fn default_solver() -> SolverBuilder {
        SolverBuilder::Linearized(Linearized::default())
    }
}

impl SimulationMode for Dynamic {
    type DynamicOnly<T: Clone + Debug> = T;

    fn dynamic_only<T: Clone + Debug>(make: impl FnOnce() -> T) -> T {
        make()
    }

    type LiftingLineWake = WakeData;

    const ITERATIVE_SOLVER_DEFAULTS: IterativeSolverDefaults = IterativeSolverDefaults {
        max_iterations_per_time_step: 20,
        damping_factor: 0.05,
        start_with_linearized_solution: false,
    };

    fn default_solver() -> SolverBuilder {
        SolverBuilder::Iterative(IterativeBuilder::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use std::any::TypeId;
    use std::mem::size_of;

    #[derive(Debug, Clone, Default, PartialEq)]
    struct History {
        values: Vec<f64>,
    }

    #[derive(Debug, Clone)]
    struct WithHistory<M: SimulationMode> {
        parameter: f64,
        history: M::DynamicOnly<History>,
    }

    impl<M: SimulationMode> WithHistory<M> {
        fn new(parameter: f64) -> Self {
            Self { parameter, history: M::dynamic_only(History::default) }
        }
    }

    impl WithHistory<Dynamic> {
        fn push(&mut self, value: f64) {
            self.history.values.push(value);
        }
    }

    #[test]
    fn markers_are_zero_sized() {
        assert_eq!(size_of::<Steady>(), 0);
        assert_eq!(size_of::<Dynamic>(), 0);
        assert_eq!(size_of::<NotUsed>(), 0);
    }

    #[test]
    fn dynamic_only_is_not_used_in_steady_mode() {
        assert_eq!(
            TypeId::of::<<Steady as SimulationMode>::DynamicOnly<History>>(),
            TypeId::of::<NotUsed>()
        );

        assert_eq!(
            size_of::<WithHistory<Steady>>(),
            size_of::<f64>(),
            "the steady structure should only contain the parameter"
        );
    }

    #[test]
    fn dynamic_only_is_the_value_in_dynamic_mode() {
        assert_eq!(
            TypeId::of::<<Dynamic as SimulationMode>::DynamicOnly<History>>(),
            TypeId::of::<History>()
        );

        let mut model = WithHistory::<Dynamic>::new(1.0);

        model.push(2.0);
        model.push(3.0);

        assert_eq!(model.history, History { values: vec![2.0, 3.0] });
        assert_eq!(model.parameter, 1.0);
    }

    #[test]
    fn generic_construction_gives_default_state() {
        let steady = WithHistory::<Steady>::new(1.0);
        let dynamic = WithHistory::<Dynamic>::new(1.0);

        assert_eq!(steady.history, NotUsed);
        assert_eq!(dynamic.history, History::default());
    }

    #[test]
    /// The state is only made in the dynamic mode, so it does not need a default value
    fn dynamic_only_is_only_made_in_dynamic_mode() {
        #[derive(Debug, Clone, PartialEq)]
        struct NoDefault(f64);

        let mut steady_calls = 0;
        let steady = Steady::dynamic_only(|| { steady_calls += 1; NoDefault(1.0) });

        assert_eq!(steady, NotUsed);
        assert_eq!(steady_calls, 0);

        assert_eq!(Dynamic::dynamic_only(|| NoDefault(2.0)), NoDefault(2.0));
    }
}
