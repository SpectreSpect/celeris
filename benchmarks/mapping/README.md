# GPU voxel map benchmark

The benchmark replays a fixed sequence of synthetic point clouds with exact
surface normals through the Celeris point-to-voxel update path. Each scan
contains part of a floor and three walls. The 16,384-point scan is a
deterministic subset of the 65,536-point scan at the same sequence index.
The benchmark uses two fixed resident spheres and four combinations of map
size and scan density.

## Run

Use the same Vulkan 1.3 and window-system requirements as the
[planner benchmark](../planner/README.md). CMake builds this target on request.
Use a Release configuration for timings.

~~~bash
cmake -S . -B build/mapping -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/mapping --target mapping_benchmark
./build/mapping/mapping_benchmark mapping-replay.csv
~~~

The display connection is used to create a hidden Vulkan window. The benchmark
uses the recorded device selected by Vulkan. It creates a fresh grid for each
combination in each of two blocks and reverses the order of combinations in
the second block. Each block contains four warm-up frames followed by 15 measured
frames per combination, yielding 120 measured updates.

## Map and timing

- The voxel side is 0.5 m and each chunk contains 16³ voxels. The fixed spheres
  have radii of 3 or 6 chunk coordinates, yielding 123 or 925 active chunks
  with capacities of 256 or 2,048. Startup and per-frame generation counts are
  checked against the fixed-residency setup.
- All four combinations use the same nominal 262,144-quad mesh budget,
  100,000-write buffers and per-write inflation. The inflation extends two
  voxels in both horizontal directions and five downward.
- Host-side input construction and upload precede all timers.
  `voxelize_ms` covers conversion into queued voxel writes and the first fence.
  `apply_ms` covers committing writes, inflation, rebuilding dirty meshes,
  indirect draw preparation and the second fence. `total_ms` spans both.
  The timed apply phase includes two instrumentation dispatches using the
  existing list-copy shader. Scalar CPU reads from their buffers follow the
  timer. Registration and LiDAR acquisition lie outside this measurement.
- `dirty_mesh_chunks` is the actual GPU dirty list before mesh rebuild. It
  includes written chunks and neighbors marked for mesh reconstruction.
  The metric counts work queued for rebuilding.
- `map_buffer_bytes` is the sum of Vulkan allocation sizes for the grid's
  buffer resources. `map_device_local_buffer_bytes` counts the subset backed
  by device-local memory types. The grid's mesh allocations are included.
  Input, telemetry and frame-system resources lie outside this buffer total.

Rows with the same `block` and `sample` correspond to the same scan position.
Times are synchronized CPU wall-clock measurements that include GPU completion.
