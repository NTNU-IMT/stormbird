"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

Empirical corrections of the velocity around the sails, for the disturbances from the ship, e.g.,
from the deck and the superstructure, and the tuning of the corrections from force measurements.
"""

from .inflow_corrections import (
    InflowCorrectionsSingleDirection,
    InflowCorrections,
    DEFAULT_WIDTH_IN_CHORD_LENGTHS,
    default_width,
    check_width,
)

# The force tuning requires pystormbird, but it is only imported when the tuning is used.
from .force_tuning import (
    ForceTuningCase,
    ForceTuningSettings,
    ForceTuningCaseResult,
    ForceTuningResult,
    InflowCorrectionsForceTuner,
)

__all__ = [
    "InflowCorrectionsSingleDirection", "InflowCorrections",
    "DEFAULT_WIDTH_IN_CHORD_LENGTHS", "default_width", "check_width",
    "ForceTuningCase", "ForceTuningSettings", "ForceTuningCaseResult", "ForceTuningResult",
    "InflowCorrectionsForceTuner",
]
