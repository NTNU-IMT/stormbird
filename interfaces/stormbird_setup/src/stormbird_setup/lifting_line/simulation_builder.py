"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)
"""
from typing import Any

from pydantic import model_serializer, model_validator

from ..base_model import StormbirdSetupBaseModel
from ..line_force_model import LineForceModelBuilder

from .solver import Linearized, Iterative
from .wake import QuasiSteadyWakeSettings, DynamicWakeBuilder

def _deserialize_solver(data: Any) -> Any:
    """Converts the solver of a settings dictionary from the JSON format of Stormbird"""
    if isinstance(data, dict) and isinstance(data.get('solver'), dict):
        solver_data = data['solver']

        if 'Linearized' in solver_data:
            data['solver'] = Linearized(**solver_data['Linearized'])
        elif 'Iterative' in solver_data:
            data['solver'] = Iterative(**solver_data['Iterative'])

    return data


def _serialize_settings(solver: Linearized | Iterative | None, wake_dict: dict[str, Any]) -> dict[str, Any]:
    """The settings in the JSON format of Stormbird. Without a solver, Stormbird uses the default
    solver of the simulation mode."""
    settings: dict[str, Any] = {}

    if isinstance(solver, Linearized):
        settings["solver"] = {"Linearized": solver.model_dump(exclude_none=True)}
    elif isinstance(solver, Iterative):
        settings["solver"] = {"Iterative": solver.model_dump(exclude_none=True)}

    settings["wake"] = wake_dict

    return settings


class QuasiSteadySettings(StormbirdSetupBaseModel):
    """
    Settings for a simulation with a quasi-steady wake, which can be used in both the steady and
    the dynamic simulation mode. Without a solver (`None`), Stormbird uses the default solver of
    the mode: the linearized solver in the steady mode, and the iterative solver in the dynamic
    mode.
    """
    solver: Linearized | Iterative | None = None
    wake: QuasiSteadyWakeSettings  = QuasiSteadyWakeSettings()

    @classmethod
    def new_steady_iterative(cls) -> "QuasiSteadySettings":
        return cls(
            solver = Iterative(
                max_iterations_per_time_step = 1000,
                damping_factor = 0.05
            ),
            wake  = QuasiSteadyWakeSettings()
        )

    @model_validator(mode='before')
    @classmethod
    def deserialize_solver(cls, data: Any) -> Any:
        return _deserialize_solver(data)

    @model_serializer
    def ser_model(self) -> dict[str, Any]:
        return _serialize_settings(self.solver, self.wake.model_dump(exclude_none=True))

class DynamicSettings(StormbirdSetupBaseModel):
    """
    Settings for a simulation with a dynamic wake, which can only be used in the dynamic
    simulation mode. Without a solver (`None`), Stormbird uses the iterative solver with the
    defaults of the dynamic mode.
    """
    solver: Iterative | Linearized | None = None
    wake: DynamicWakeBuilder = DynamicWakeBuilder()

    @model_validator(mode='before')
    @classmethod
    def deserialize_solver(cls, data: Any) -> Any:
        return _deserialize_solver(data)

    @model_serializer
    def ser_model(self) -> dict[str, Any]:
        return _serialize_settings(self.solver, self.wake.model_dump(exclude_none=True))

class SimulationBuilder(StormbirdSetupBaseModel):
    line_force_model: LineForceModelBuilder = LineForceModelBuilder()
    simulation_settings: QuasiSteadySettings | DynamicSettings = QuasiSteadySettings()
    
    @model_validator(mode='before')
    @classmethod
    def deserialize_simulation_settings(cls, data: Any) -> Any:
        if isinstance(data, dict) and 'simulation_settings' in data:
            settings_data = data['simulation_settings']
            if isinstance(settings_data, dict):
                if 'QuasiSteady' in settings_data:
                    data['simulation_settings'] = QuasiSteadySettings(**settings_data['QuasiSteady'])
                elif 'Dynamic' in settings_data:
                    data['simulation_settings'] = DynamicSettings(**settings_data['Dynamic'])
        return data

    @model_validator(mode='after')
    def check_dynamic_stall(self) -> "SimulationBuilder":
        '''
        The dynamic stall model depends on the time history of the flow, and is therefore only
        allowed in dynamic simulations.
        '''
        if self.line_force_model.has_dynamic_stall() and not self.dynamic():
            raise ValueError(
                "The dynamic stall model can only be used together with dynamic simulation settings"
            )

        return self

    @model_serializer
    def ser_model(self) -> dict[str, Any]:
        line_force_model_dict = self.line_force_model.model_dump(exclude_none=True)
        simulation_settings_dict = self.simulation_settings.model_dump(exclude_none=True)

        if isinstance(self.simulation_settings, QuasiSteadySettings):
            return {
                "line_force_model": line_force_model_dict,
                "simulation_settings": {
                    "QuasiSteady": simulation_settings_dict
                }
            }
        elif isinstance(self.simulation_settings, DynamicSettings):
            return {
                "line_force_model": line_force_model_dict,
                "simulation_settings": {
                    "Dynamic": simulation_settings_dict
                }
            }
            
    def dynamic(self) -> bool:
        return isinstance(self.simulation_settings, DynamicSettings)
