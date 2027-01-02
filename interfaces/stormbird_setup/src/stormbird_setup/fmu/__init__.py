"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

Setup of the Stormbird FMUs.
"""

from .lifting_line_fmu import LiftingLineDynamicFmuParameters, LiftingLineSteadyFmuParameters

__all__ = [
    "LiftingLineDynamicFmuParameters",
    "LiftingLineSteadyFmuParameters",
]
