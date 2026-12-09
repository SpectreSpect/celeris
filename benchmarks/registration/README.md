# GICP replay against synchronized Webots poses

The explicit benchmark target uses the existing Vulkan normal estimator,
point-map insertion and GICP registration. Build in Release mode and run it
from a desktop session with a Vulkan-capable GPU and display connection.

~~~bash
cmake --build build/smac --target registration_benchmark
./build/smac/registration_benchmark /path/to/recording/ground_truth.csv estimates.csv
~~~

The manifest has one row per scan in increasing simulation-time order. Each
unquoted, comma-separated row contains the frame index, timestamp in ns,
translation in metres, all nine row-major elements of the sensor-to-world
rotation, width, height, and an organized point-file path with no spaces relative
to the manifest. Each point file starts with a little-endian uint32 count,
followed by that many little-endian float32 XYZ triples in layer-major order.
The sensor and world use Webots' right-handed Z-up frame. The benchmark converts
both frames to Celeris' Y-up frame with `(x, y, z) → (x, z, -y)`.

The known pose of the first frame initializes the point map. At later frames
the initial guess is the previous GICP estimate. The fitted scan is inserted
into the map and used by later registrations. The three conditions each start
with a fresh map: the original data, Gaussian radial noise with 2 cm standard
deviation and a per-frame seed, and removal of every fourth ray column. Invalid
returns retain their indices so the GPU normal estimator can use the original
scan layout. The near-origin cutoff is 4 m. The existing GICP fit uses up to ten
iterations per frame.

The output includes the synchronized reference, initial guess and result,
along with Euclidean translation error and the rotation angle between the
estimated and reference orientations. Exclude the initial frame
(`fitted=0`) from summaries of registration error. The internal GICP residual
is a fit diagnostic. The timed `fit_ms` field excludes cloud loading, normal
estimation and point-map insertion.

This benchmark evaluates scan registration on a controlled sensor sequence.
It initializes from one known pose and bypasses live transport, motion
compensation and IMU fusion. The Webots world and recording used in the paper
experiment are in the accompanying data archive.
