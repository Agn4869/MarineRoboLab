# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Compare PID and three ADRC depth controllers and export trajectories."""

from simulation.visualization.depth_comparison import (
    COLORS, configure_style, controllers, main, plot_trajectories,
    run_comparison, sensor_model, write_metrics,
)

__all__ = ["COLORS", "configure_style", "controllers", "main", "plot_trajectories",
           "run_comparison", "sensor_model", "write_metrics"]


if __name__ == "__main__":
    main()
