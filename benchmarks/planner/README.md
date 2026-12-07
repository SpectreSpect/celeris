# Planner benchmark

The benchmark runs the flat Celeris presets and writes one CSV row per scene and planner.
The Vulkan runner opens a hidden window and needs a display connection.

## Compare with Nav2 Smac

Build with the optional Nav2 dependencies from ROS 2 Humble.

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build/smac -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCELERIS_BUILD_SMAC_BENCHMARK=ON
cmake --build build/smac --target planner_benchmark
./build/smac/planner_benchmark --compare-smac comparison.csv
```

The same build exposes **Smac Hybrid A*** in the app. Launch `./build/smac/app`,
choose a flat test scene, select the planner under **A* → Planner**, and press **3**.
The app keeps the latest result from each planner for the current scene and markers.
Smac shows its final route over the loaded flat map, including any pillars placed by hand.

`--compare-smac` compares VoxNav-GPU with the unimpended guide against Smac across all
flat scenes. Combine it with `--compare-turns` to run both VoxNav-GPU guide modes and Smac
on the right-angle scenes. The CSV's `planner` field includes the installed Smac version.

Both runners use the same scene, 0.5 m cells, rear-axle start and goal poses, vehicle
geometry, minimum turning radius, and a 5,000-expansion limit. The Smac run uses
`REEDS_SHEPP`, 72 heading bins (5°), a polygon footprint, and its analytic goal connection.
Its costmap is binary, with the ground outside the Celeris chunk sphere marked unknown.
The maximum analytic connection length is four times the minimum turning radius. On the
right-angle presets, VoxNav-GPU tries Reeds–Shepp only near the goal. Smac uses its native
analytic policy throughout the search.
It calls the search core directly, so the returned poses come from the search without
the Nav2 plugin's path smoothing. Smac's search tolerance uses its heuristic, and the CSV
goal tolerances describe the common validation of the returned poses.

The same validator checks both routes against the vehicle's swept body on the flat map.
A VoxNav-GPU run uses the configured vehicle dimensions for collision checks by default
and reports `voxnav_gpu_vehicle_bounds` in the CSV. Use `--legacy-footprint` to reproduce
the previous centerline-only VoxNav-GPU checks, reported as `voxnav_gpu`.
A planner can report `found` while the validator records `invalid_path`. Read `status` for
valid route counts. The validator uses the interpolation between each planner's returned
samples. Search time excludes map setup and validation. Smac's reported reverse length and
gear changes are inferred from the returned poses. Use a Release build when comparing
timings against the installed Nav2 binaries.

`expanded_states` is each planner's native search counter. In Smac it includes the
visited node from which an analytic connection succeeds. VoxNav-GPU increments its
counter after generating successors, which excludes that terminal node.
