"""Pystormbird - Python interface to Stormbird."""

import sys
from pystormbird import _native

# Register native submodules in sys.modules so they're importable
sys.modules['pystormbird._native.lifting_line'] = _native.lifting_line
sys.modules['pystormbird._native.section_models'] = _native.section_models
sys.modules['pystormbird._native.line_force_model'] = _native.line_force_model
sys.modules['pystormbird._native.wind'] = _native.wind
sys.modules['pystormbird._native.smoothing'] = _native.smoothing
sys.modules['pystormbird._native.inflow_corrections'] = _native.inflow_corrections

# Re-export top-level classes
from pystormbird._native import (
    AppliedMotion,
    SimulationResult,
    SingleSailResult,
    SectionalForcesInput,
    SectionalForces,
    IntegratedValues,
)

# Make submodules available
from pystormbird import lifting_line
from pystormbird import section_models
from pystormbird import line_force_model
from pystormbird import wind
from pystormbird import smoothing
from pystormbird import inflow_corrections

__all__ = [
    "AppliedMotion",
    "SimulationResult",
    "SingleSailResult",
    "SectionalForcesInput",
    "SectionalForces",
    "IntegratedValues",
    "lifting_line",
    "section_models",
    "line_force_model",
    "wind",
    "smoothing",
    "inflow_corrections",
]