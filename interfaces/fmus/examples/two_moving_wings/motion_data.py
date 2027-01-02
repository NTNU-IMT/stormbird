import pandas as pd
import numpy as np

def write_motion_data(
    *,
    period: float,
    end_time: float,
    time_step: float,
    file_path: str
):
    t = np.arange(0, end_time + 1e-6, time_step)

    omega = 2 * np.pi / period

    roll_amplitude = 10.0 # degrees

    # Roll motion, in degrees, and the angular velocity around the x-axis of the ship, in degrees
    # per second, which is the time derivative of the roll angle when only the roll is non-zero. The
    # Stormbird FMU always uses the velocity input, so it must be consistent with the rotation.
    x_rotation = roll_amplitude * np.sin(omega * t)
    x_angular_velocity = roll_amplitude * omega * np.cos(omega * t)

    zeros = np.zeros_like(t)

    out_dict = {
        "time": t,
        "x_position": zeros,
        "y_position": zeros,
        "z_position": zeros,
        "x_rotation": x_rotation,
        "y_rotation": zeros,
        "z_rotation": zeros,
        "x_angular_velocity": x_angular_velocity,
        "y_angular_velocity": zeros,
        "z_angular_velocity": zeros,
    }

    df = pd.DataFrame(out_dict)

    df.to_csv(file_path, index=False)
