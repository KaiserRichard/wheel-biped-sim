# Command delay at the simulation interface

![Command age by joint in the simulated controller-manager run](figures/ros2-hal-command-ages.svg)

**SIMULATED:** A controller sends effort commands through per-joint delay queues into the wheel-biped model. **CALCULATED:** The archived run contains `19,980` command records; the largest recorded age is `6.491 ms` [COMPUTED from `studies/ros2_hal/command_ages.csv`]. The age includes scheduling and queue delay; it is not measured hardware latency. The interface loads only the simulation backend and reuses the repository's existing CAD meshes.

From the repository root, with Python and PyYAML, check the trace and regenerate the figure to a scratch path:

```sh
study=studies/ros2_hal
PYTHONPATH="$study/wbr_hal" python -B -m unittest discover -s "$study/wbr_hal/test" -v
PYTHONPATH="$study/wbr_hal" python -B -m wbr_hal.plot_command_ages \
  "$study/command_ages.csv" command-ages.svg --schedule "$study/wbr_hal/config/delay_schedule.yaml"
```

For a live simulation in a disposable checkout, use a sourced ROS 2 Jazzy environment [FROM FILE: archived verification] with the control packages and discoverable MuJoCo C headers/library:

```sh
colcon build --base-paths studies/ros2_hal --packages-select wbr_hal \
  --cmake-args -DBUILD_TESTING=ON -DWBR_HAL_REQUIRE_MUJOCO=ON
. install/setup.bash
colcon test --base-paths studies/ros2_hal --packages-select wbr_hal --return-code-on-test-failure
colcon test-result --verbose
ROS_LOCALHOST_ONLY=1 ros2 launch wbr_hal hal_demo.launch.py output_dir:=results/hal-demo
```

The archived launch used the same fixture and mesh bytes. The live launch was not repeated for this release. Simulation only: no device or bus connection.
