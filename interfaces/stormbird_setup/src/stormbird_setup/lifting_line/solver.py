"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)
"""

from ..base_model import StormbirdSetupBaseModel
from .velocity_corrections import InducedVelocitySettings

from enum import Enum

class InducedVelocityCorrectionMethod(Enum):
    NoCorrection = "NoCorrection"
    FullCorrection = "FullCorrection"

class VariableToUpdate(Enum):
    CirculationStrength = "CirculationStrength"
    AngleOfAttack = "AngleOfAttack"

class Linearized(StormbirdSetupBaseModel):
    """
    Settings for the linearized lifting line solver. Fields that are `None` are not written to the
    setup, and get the defaults of Stormbird.
    """
    induced_velocities: InducedVelocitySettings = InducedVelocitySettings()
    disable_viscous_corrections: bool | None = None
    induced_velocity_correction_method: InducedVelocityCorrectionMethod | None = None
    """
    How the induced velocities are updated after the viscous correction. The default in Stormbird,
    NoCorrection, uses the induced velocities from the linear solution, so that the correction of
    the circulation and the forces use the same angles of attack. FullCorrection was the default
    in earlier versions, and can give a jump in the lift right before stall.
    """


class Iterative(StormbirdSetupBaseModel):
    """
    Settings for the iterative lifting line solver. Fields that are `None` are not written to the
    setup, and get the defaults of Stormbird. The defaults of `max_iterations_per_time_step`,
    `damping_factor` and `start_with_linearized_solution` depend on the simulation mode (steady or
    dynamic), which is chosen when the model is built, see the Stormbird documentation.
    """
    max_iterations_per_time_step: int | None = None
    damping_factor: float | None = None
    residual_tolerance_absolute: float | None = None
    strength_difference_tolerance: float | None = None
    induced_velocities: InducedVelocitySettings = InducedVelocitySettings()
    use_raw_circulation_during_iterations: bool | None = None
    start_with_linearized_solution: bool | None = None
    correction_factor_initial_solution: float | None = None
    variable_to_update: VariableToUpdate | None = None
