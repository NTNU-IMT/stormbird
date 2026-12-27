"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)
"""

from .solver import InducedVelocityCorrectionMethod, Linearized, Iterative, VariableToUpdate
from .wake import SymmetryCondition, SymmetryPlane, SymmetryPlaneFrame, SymmetryConditionInput, ViscousCoreLength, QuasiSteadyWakeSettings, DynamicWakeBuilder, ViscousCoreLengthEvolution, FirstWakePointsDirection
from .simulation_builder import QuasiSteadySettings, DynamicSettings, SimulationBuilder
from .velocity_corrections import (
    InducedVelocitySettings,
    SelfInducedVelocityCorrection,
    SelfInducedVelocityCorrectionType,
    TotalVelocityCorrection,
    TotalVelocityCorrectionType,
)
from .complete_sail_model import CompleteSailModelBuilder

__all__ = [
    "InducedVelocityCorrectionMethod", "Linearized", "Iterative", "VariableToUpdate",
    "SymmetryCondition", "SymmetryPlane", "SymmetryPlaneFrame", "SymmetryConditionInput", "ViscousCoreLength", "QuasiSteadyWakeSettings", "DynamicWakeBuilder", "ViscousCoreLengthEvolution", "FirstWakePointsDirection",
    "QuasiSteadySettings", "DynamicSettings", "SimulationBuilder",
    "InducedVelocitySettings", "SelfInducedVelocityCorrection", "SelfInducedVelocityCorrectionType",
    "TotalVelocityCorrection", "TotalVelocityCorrectionType",
    "CompleteSailModelBuilder"
]
