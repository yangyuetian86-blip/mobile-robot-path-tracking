import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def generate_reference_path(num_points: int = 500):
    """
    Generate a simple S-shaped reference path.
    """
    x_ref = np.linspace(0, 20, num_points)
    y_ref = 2.0 * np.sin(0.5 * x_ref)
    return x_ref, y_ref


def find_target_point(x, y, x_ref, y_ref, lookahead_index=10):
    """
    Find the nearest reference point and select a lookahead target point.
    """
    distances = np.sqrt((x_ref - x) ** 2 + (y_ref - y) ** 2)
    nearest_index = int(np.argmin(distances))

    target_index = min(nearest_index + lookahead_index, len(x_ref) - 1)
    return x_ref[target_index], y_ref[target_index], distances[nearest_index]


def simulate():
    # Output folder
    result_dir = Path("results")
    result_dir.mkdir(exist_ok=True)

    # Reference path
    x_ref, y_ref = generate_reference_path()

    # Robot initial state
    x = 0.0
    y = -1.0
    theta = 0.0

    # Simulation parameters
    dt = 0.05
    total_time = 30.0
    steps = int(total_time / dt)

    # Controller parameters
    v = 1.0
    k_omega = 2.5
    lookahead_index = 12

    # Logs
    x_log = []
    y_log = []
    theta_log = []
    error_log = []
    time_log = []

    for step in range(steps):
        t = step * dt

        target_x, target_y, tracking_error = find_target_point(
            x, y, x_ref, y_ref, lookahead_index
        )

        # Heading control
        target_angle = math.atan2(target_y - y, target_x - x)
        heading_error = normalize_angle(target_angle - theta)

        omega = k_omega * heading_error

        # Differential-drive / unicycle model
        x += v * math.cos(theta) * dt
        y += v * math.sin(theta) * dt
        theta += omega * dt
        theta = normalize_angle(theta)

        # Store data
        x_log.append(x)
        y_log.append(y)
        theta_log.append(theta)
        error_log.append(tracking_error)
        time_log.append(t)

        # Stop if robot reaches the end of the path
        if x >= x_ref[-1]:
            break

    # Plot trajectory
    plt.figure(figsize=(8, 5))
    plt.plot(x_ref, y_ref, label="Reference path")
    plt.plot(x_log, y_log, label="Robot trajectory")
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Mobile Robot Path Tracking")
    plt.legend()
    plt.grid(True)
    plt.axis("equal")
    plt.tight_layout()
    plt.savefig(result_dir / "trajectory_tracking.png", dpi=300)
    plt.close()

    # Plot tracking error
    plt.figure(figsize=(8, 4))
    plt.plot(time_log, error_log)
    plt.xlabel("Time [s]")
    plt.ylabel("Tracking error [m]")
    plt.title("Tracking Error Over Time")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(result_dir / "tracking_error.png", dpi=300)
    plt.close()

    print("Simulation finished.")
    print("Saved results:")
    print("- results/trajectory_tracking.png")
    print("- results/tracking_error.png")


if __name__ == "__main__":
    simulate()