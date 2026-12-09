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

### Time both planners with prepared maps

```bash
./build/smac/planner_benchmark --compare-smac --timing timing.csv
```

For each preset, the runner prepares both maps, runs one warm-up per planner and
records 30 paired samples. The planners alternate going first. Each request
builds its own search state. VoxNav uses the unimpended guide, early analytic
connections and both directions across all presets, including the right-angle
scenes. Smac uses its native analytic policy. The same swept-body and goal
validator checks the resulting paths outside the planning timer.

VoxNav copies the voxel chunks from the frozen GPU scene before the warm-up.
The benchmark fails if VoxNav requests a missing chunk or reports a chunk
readback during a sample. Its timed work includes grid A*, GPU computation
of the unimpended guide, and the nonholonomic search. Smac's timed work
includes its per-request heuristic and search. `scene_load_ms` covers scene
preparation for each planner in this mode. `voxel_preload_ms` gives the
additional one-time VoxNav transfer. These times repeat across the rows for one
scene. `sample` pairs trials from the two planners.

Compare planning times on paired valid paths. Report validation failures and
search limits separately, with their elapsed times understood as time to that
outcome. Use the same Release build and default options for both planners.

### Reference and vertical-clearance evaluation

~~~bash
./build/smac/planner_benchmark --compare-smac --timing --export-geometry flat.csv
./build/smac/planner_benchmark --compare-turns --without-guide --timing --samples 9 \
  --export-geometry guide.csv
./build/smac/planner_benchmark --compare-smac --vertical-clearance --timing --samples 10 \
  --export-geometry vertical.csv
./build/smac/planner_benchmark --compare-smac --vertical-clearance --rectangular-footprint \
  --export-geometry vertical-rectangular.csv
python3 benchmarks/planner/plot_reference_evaluation.py \
  --flat flat.csv --guide guide.csv --volume vertical.csv \
  --rectangular-volume vertical-rectangular.csv --output figures
~~~

The guide comparison keeps the grid reachability check and permits analytic
connections only near the goal across all three modes. The third mode uses
horizontal goal distance as its heuristic and supplies no guide points. The
timed cases rotate execution order and keep the voxel snapshot loaded.

The vertical-clearance group uses shared voxel spans for the floor platform and
overhead obstacle. Four scenes vary those features independently. Two more put
the same roof just past the raised floor or far enough past it to let the vehicle
descend first. Smac receives a 2D costmap where an obstacle span blocks its column
when it overlaps the vehicle height above the support in that column. The near
roof tests a body that can span columns at different support heights.
The benchmark lifts a Smac path onto the declared support and retains the native
heights from VoxNav. An independent validator checks both reported heights and a
support-lifted copy using an upright yaw-oriented body prism and the original
obstacle spans. It permits a one-voxel step and a height transition within one
voxel of a support boundary. Route lengths are measured in X/Z. The optional
rectangular-footprint run uses the existing direct body checks and includes any
on-demand chunk reads. Its time belongs to that separate configuration.

Geometry exports include the exact scene spans, endpoint poses, first measured
route and VoxNav guide points. The figure script uses Matplotlib and generates
PNG and SVG files with the same axes within each scene. Its summaries report
timing and search counters for every outcome and path metrics for valid paths.

Both runners use the same scene, 0.5 m cells, rear-axle start and goal poses, vehicle
geometry, minimum turning radius, and a 5,000-expansion limit. The Smac run uses
`REEDS_SHEPP`, 72 heading bins (5°), a polygon footprint, and its analytic goal connection.
Its costmap is binary, with the ground outside the Celeris chunk sphere marked unknown.
The maximum analytic connection length is four times the minimum turning radius. Outside
the timing mode, VoxNav-GPU tries Reeds–Shepp only near the goal on the right-angle presets.
Smac uses its native analytic policy throughout the search.
It calls the search core directly, so the returned poses come from the search without
the Nav2 plugin's path smoothing. Smac's search tolerance uses its heuristic, and the CSV
goal tolerances describe the common validation of the returned poses.

The same validator checks both routes against the vehicle's swept body on the flat map.
By default, VoxNav-GPU checks five vehicle samples against the inflated GPU map and
reports `voxnav_gpu_inflated_map` in the CSV. Use `--rectangular-footprint` for the swept
rectangular body check (`voxnav_gpu_vehicle_bounds`) or `--legacy-footprint` for the
uninflated centerline check (`voxnav_gpu`). Choose at most one override.
`--no-reference-clearance` separately disables the preferred wall clearance of the grid
route and its shortcuts. Both stages use the same horizontal inflation rule on the GPU.
New CSVs record the configured clearance in
`preferred_reference_clearance_m`. VoxNav may fall back to the original grid passability
in a narrow corridor or when a marker is close to an obstacle.
A planner can report `found` while the validator records `invalid_path`. Read `status` for
valid route counts. The validator uses the interpolation between each planner's returned
samples. Search time excludes map setup and validation. Smac's reported reverse length and
gear changes are inferred from the returned poses. Use a Release build when comparing
timings against the installed Nav2 binaries.

`scene_load_ms` measures map preparation separately from `plan_ms`. Each scene
is loaded once, so the two guide rows in `--compare-turns` share the same VoxNav
load time. The timing mode also records Smac's map preparation.

`expanded_states` is each planner's native search counter. In Smac it includes the
visited node from which an analytic connection succeeds. VoxNav-GPU increments its
counter after generating successors, which excludes that terminal node.

VoxNav-GPU allows reverse motion by default. With `--prefer-forward`, a permitted
Reeds–Shepp shot from the start can finish the route in either gear if it passes
collision checks and keeps the same gear throughout. The goal connection mode still
determines when shots are attempted. If the route requires search, the first pass
uses only forward motion for up to 256 expansions, including forward-only shots
from later states. It can also finish within the original goal tolerances. If this
pass finds no route, the planner retries with both gears and allows gear changes.
Both passes share the total expansion budget. The CSV's `motion_direction_policy`
is `allow_reverse` or `prefer_forward` for VoxNav-GPU and empty for Smac.

Use `--batch-chunk-reads` to read the support chunk below a vertical seam together
with the requested chunk. The
`raw_*`, `guide_*` and `body_*` CSV columns record the number of chunks read,
submissions, total read time and the time spent waiting on the Vulkan fence.
Outside `--timing`, each new request starts with an empty readback cache.

`nonholonomic_astar_ms` records VoxNav-GPU's total nonholonomic search time.
`initialize_ms` includes the grid search (`plain_astar_ms`), preparation of the
unimpended guide (`unimpended_path_ms`) and the rest of search initialization.
Use `--profile-nonholonomic` for cumulative times and call counts for Reeds–Shepp
connections (`shot_*`), collision checks within those connections (`shot_passability_*`),
collision checks for motion primitives (`primitive_passability_*`), and heuristic
evaluation (`heuristic_*`). `shot_ms` already includes `shot_passability_ms`.

The same flag records four non-overlapping footprint timings and their call counts.

- `footprint_ground_*` measures the initial centerline terrain check of each candidate path.
- `footprint_support_*` measures wheel-sample support checks at the evaluated poses.
- `footprint_body_pose_*` measures body collision checks at the evaluated poses.
- `footprint_body_sweep_*` measures the swept-body check between poses, including its
  intermediate body checks.

These four timings are part of `shot_passability_ms` and `primitive_passability_ms`.
For diagnostics on prepared maps, add `--profile-nonholonomic` to
`--compare-smac --timing`. Detailed timers add overhead, so use a separate run
without the profiling flag to compare overall planner times. Smac rows leave
these VoxNav-specific columns empty.

## Compare the state identity used for deduplication

~~~bash
./build/smac/planner_benchmark --compare-state-keys --timing --samples 12 \
  --export-geometry state-key-flat.csv
./build/smac/planner_benchmark --compare-state-keys --compare-turns --timing --samples 12 \
  --export-geometry state-key-turns.csv
python3 benchmarks/planner/plot_state_key_evaluation.py \
  --input state-key-flat.csv --output flat
python3 benchmarks/planner/plot_state_key_evaluation.py \
  --input state-key-turns.csv --output turns
~~~

The four configurations share the same 0.5 m pose grid and heading bins,
vehicle, inflated map, starting and goal poses, unimpended guide, expansion
budget and goal tolerances. The `state_key_mode` column identifies the pose
key, the pose with incoming motion direction, the pose with active guide index,
or the pose with both. Each key governs best-cost pruning, the closed set and
parent lookup during reconstruction. The active guide index is the one the node
would use after advancing past a reached waypoint. The heuristic requests a goal
connection only after a successor passes the deduplication checks.

For each scene, preload one snapshot and run one warm-up per key. The four keys
then share one timed block per sample, with a rotating order. The flat series
uses the normal analytic connection policy on all 21 scenes. Adding
`--compare-turns` selects four existing turn presets and allows analytic
connections only near the goal. The three-way reference-path ablation remains
a separate experiment.

Use the common validator and report failures, including the expansion limit,
alongside the result for each mode. Compare times on pairs with valid paths from
both configurations. A direct analytic connection can finish with zero expansions
before the key distinguishes any successors. The geometry CSV identifies the
key for each route and guide from the first measured sample.
The benchmark above uses aggregate search times. With detailed profiling, the
early guide index calculation in expanded keys is outside the heuristic timer
because it precedes deduplication.

## Compare with VoxNav2D

VoxNav2D is the planar CPU implementation of the weighted grid search,
passability-window guide compression and guide-directed kinematic search.
The benchmark shares scene geometry, vehicle geometry, state discretization,
motion primitive settings, expansion limits and goal tolerances between the
two VoxNav implementations. VoxNav2D uses a finite dense X/Z grid, CPU
collision masks and no terrain-height state during search. The inflated-map
variant uses longitudinal footprint samples. The rectangular variant checks
the oriented body against the projected grid.

`--compare-voxnav-2d` runs VoxNav2D alongside every selected VoxNav-GPU
configuration. With `--compare-smac`, both planar planners use the same
height-aware projection of the voxel scene. A column's projected occupancy
depends on the obstacles and local support in that column. The common external
validator checks the planar paths against the original geometry. For vertical
presets it first assigns rear-axle height from the known support surface. Thus
validity in the projection and validity under the 3D validator can differ.
The guide and key ablations compare the two VoxNav versions, which expose the
same set of guide and key modes.

~~~bash
benchmark=./build/smac/planner_benchmark
"$benchmark" --compare-smac --compare-voxnav-2d --timing \
  --export-geometry flat.csv
"$benchmark" --compare-turns --without-guide --compare-voxnav-2d --timing --samples 9 \
  --export-geometry turns.csv
"$benchmark" --compare-smac --compare-voxnav-2d --vertical-clearance --timing --samples 10 \
  --export-geometry vertical.csv
"$benchmark" --compare-smac --compare-voxnav-2d --vertical-clearance --rectangular-footprint \
  --export-geometry vertical-rectangular.csv
"$benchmark" --compare-state-keys --compare-voxnav-2d --timing --samples 12 \
  --export-geometry state-key-flat.csv
"$benchmark" --compare-state-keys --compare-turns --compare-voxnav-2d --timing --samples 12 \
  --export-geometry state-key-turns.csv
~~~

Each timed series prepares the scene once, warms up each selected planner and
configuration, and rotates their execution order across matched requests.
`plan_ms` includes the weighted grid search, guide preparation and nonholonomic
search for both VoxNav versions, and native heuristic preparation and search
for Smac. VoxNav2D includes sampled route reconstruction in its search time.
Smac converts its native route to world coordinates after the timer.
Map preparation, path validation and CSV export are outside `plan_ms`.

The new comparison rows identify the method as `voxnav_2d` or
`voxnav_2d_vehicle_bounds`. Their native nonholonomic `expanded_states` counts
states that generate successors. `grid_expanded_states` counts VoxNav2D's
preliminary grid expansions. `planar_projection_ms` records the one shared
projection cost for a scene on the two planar rows. `scene_load_ms` then
reports each planner's own map preparation, including mask creation for
VoxNav2D and the costmap copy for Smac. VoxNav-GPU's preload remains separately
reported in `voxel_preload_ms`. The two additional CSV columns appear when
VoxNav2D is selected.

Use the single-request rectangular diagnostic for qualitative clearance
comparisons. It allows on-demand voxel readback, so its reported times have a
different measurement boundary from the prepared-map runs. Benchmarking CPU
planning alone is also possible by replacing `--compare-voxnav-2d` with
`--voxnav-2d-only` and omitting `--compare-smac`. That mode does not initialize
Vulkan and can run without a display after building the executable.
