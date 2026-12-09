#pragma once

#include <vector>

#include "path_metrics.h"

namespace planner_benchmark {
    struct VolumePathPoint {
        PathPoint planar;
        double height_m; // World height of the vehicle base at the rear axle.
    };

    /*
        Lift a planar route onto the declared support. It is level at Y=0 except
        inside a standable column, whose top gives the local support height.
        The fixture requires support columns without overlapping obstacle spans.
        Insert samples at voxel boundaries so a sparse path cannot skip a change
        of height. A step is represented by a vertical interval at the boundary.
    */
    [[nodiscard]]
    std::vector<VolumePathPoint> lift_path_to_support(
        std::span<const PathPoint> path,
        std::span<const terrain::Pillar> columns,
        double voxel_size);

    /*
        Evaluate the reported Y coordinates and an independent support lift of the
        same X/Z route. The model accepts early or late height transitions within one
        voxel of a support boundary and height steps of at most one voxel.
        Standable columns are modeled as support. Other columns are closed obstacle
        prisms. The vehicle is an upright rectangular prism with the configured yaw
        and height. Clearance is the minimum body-to-obstacle distance across both
        sweeps. Length and endpoint tolerances retain the planar metrics convention.
    */
    [[nodiscard]]
    PathMetrics measure_volume_path(
        std::span<const VolumePathPoint> path,
        Pose start,
        Pose goal,
        const VehicleGeometry& vehicle,
        std::span<const terrain::Pillar> columns,
        double voxel_size);
}
