

import argparse

import numpy as np
import polars as pl
import matplotlib.pyplot as plt

from tqdm import tqdm

from stormbird_setup.spatial_vector import SpatialVector
from stormbird_setup.section_models import SectionModel, Foil, DynamicStallModelBuilder
from stormbird_setup.line_force_model import LineForceModelBuilder, WingBuilder, ForceCalculationSettings
from stormbird_setup.lifting_line.simulation_builder import SimulationBuilder, DynamicSettings, QuasiSteadySettings
from stormbird_setup.lifting_line.solver import Iterative
from stormbird_setup.lifting_line.wake import DynamicWakeBuilder, QuasiSteadyWakeSettings, SymmetryCondition

from stormbird_setup.circulation_corrections import CirculationCorrectionBuilder

from pystormbird.lifting_line import SimulationDynamic

def read_csv(file_name: str) -> pl.DataFrame:
    '''
    Reads a csv file with digitized data, where the values can contain extra white space.
    '''
    return pl.read_csv(file_name, infer_schema=False).with_columns(
        pl.all().str.strip_chars().cast(pl.Float64)
    )

if __name__ == "__main__":
    argument_parser = argparse.ArgumentParser()
    argument_parser.add_argument(
        "--quasi-steady",
        action="store_true",
        help="Use quasi-steady simulation settings instead of dynamic. Also turns off dynamic stall"
    )
    argument_parser.add_argument(
        "--no-dynamic-stall",
        action="store_true",
        help="Turn off the dynamic stall model in the dynamic simulation"
    )

    args = argument_parser.parse_args()

    dynamic = not args.quasi_steady
    use_dynamic_stall = not args.no_dynamic_stall

    chord = 0.2 + 0.15
    start_height = 0.1
    span = 1.0
    virtual_extension = 0.05 * span
    nr_sections = 32
    velocity = 30.0
    density = 1.225
    
    force_factor = 0.5 * density * chord * span * velocity**2
    
    time_step = 0.25 * chord / velocity
    
    dynamic_stall = DynamicStallModelBuilder(
        pressure_time_constant = 1.7,
        separation_time_constant = 3.0
    ) if (dynamic and use_dynamic_stall) else None
    
    wing_builder = WingBuilder(
        section_points=[
            SpatialVector(z=start_height),
            SpatialVector(z=start_height + span),
            SpatialVector(z=start_height + span + virtual_extension)
        ],
        chord_vectors = [
            SpatialVector(x=chord),
            SpatialVector(x=chord),
            SpatialVector(x=chord)
        ],
        line_segment_is_virtual = [False, True],
        section_model = SectionModel(
            model=Foil(
                cl_zero_angle=1.3,
                mean_positive_stall_angle=np.radians(12.0),
                stall_range = np.radians(5.0),
                cl_max_after_stall = 0.75
            )
        ),
        dynamic_stall = dynamic_stall,
    )
    
    line_force_model = LineForceModelBuilder(
        nr_sections = nr_sections, 
        density = density,
        circulation_correction = CirculationCorrectionBuilder.new_gaussian_smoothing(
            smoothing_length_factor = 0.05
        ),
        force_calculation_settings = ForceCalculationSettings(
            include_viscous_lift_in_the_circulation = True
        )
    )
    
    line_force_model.add_wing_builder(wing_builder)
    
    simulation_builder = SimulationBuilder(
        line_force_model = line_force_model,
        simulation_settings = DynamicSettings(
            wake = DynamicWakeBuilder(
                symmetry_condition = SymmetryCondition.Z,
                first_panel_relative_length = time_step * velocity / chord
            ),
            solver = Iterative(
                max_iterations_per_time_step=20,
                damping_factor = 0.25
            )
        ) if dynamic else QuasiSteadySettings(
            wake = QuasiSteadyWakeSettings(
                symmetry_condition = SymmetryCondition.Z,
            ),
            solver = Iterative(
                max_iterations_per_time_step=200,
                damping_factor = 0.05
            )
        ),
    )
    
    simulation = SimulationDynamic(simulation_builder.to_json_string())
    
    velocity_points = simulation.get_freestream_velocity_points()
    
    freestream_velocity = []
    for _point in velocity_points:
        freestream_velocity.append([velocity, 0.0, 0.0])
        
    dalpha_dt = np.radians(0.5)
    
    end_time = np.radians(100.0) / dalpha_dt
    
    nr_time_steps = int(end_time / time_step)
    
    time = 0.0
    local_wing_angle = np.radians(5.0)
    
    cl = []
    angles_of_attack = []
    
    turned_around = False
    
    direction_indices = []
    
    for time_index in tqdm(range(nr_time_steps)):
        if np.abs(local_wing_angle) > np.radians(35) and not turned_around:
           turned_around = True 
        
        if turned_around:
            local_wing_angle += dalpha_dt * time_step
            direction_indices.append(-1)
        else:
            local_wing_angle -= dalpha_dt * time_step
            direction_indices.append(1)
            
        angles_of_attack.append(-local_wing_angle)
        
        simulation.set_local_wing_angles([local_wing_angle])
        
        result = simulation.do_step(
            time = time,
            time_step = time_step,
            freestream_velocity = freestream_velocity,
        )
        
        forces = result.integrated_forces_sum()
        
        cl.append(forces[1] / force_factor)
        
        time += time_step
        
    increasing_indices = np.where(np.array(direction_indices) == 1)
    decreasing_indices = np.where(np.array(direction_indices) == -1)
    
    plt.plot(np.degrees(angles_of_attack)[increasing_indices], np.array(cl)[increasing_indices], label="LL, increasing")
    plt.plot(np.degrees(angles_of_attack)[decreasing_indices], np.array(cl)[decreasing_indices], label="LL, decreasing")
    
    increasing_cl = read_csv("increasing_cl.csv")
    decreasing_cl = read_csv("decreasing_cl.csv")
    
    plt.plot(increasing_cl["angle"].to_numpy(), increasing_cl["cl"].to_numpy(), '--', label="Exp, increasing")
    plt.plot(decreasing_cl["angle"].to_numpy(), decreasing_cl["cl"].to_numpy(), '--', label="Exp, decreasing")
    
    plt.xlim(-10, 35)
    plt.ylim(0, 2.0)
    
    plt.legend()
    
    plt.show()
