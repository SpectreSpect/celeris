#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "../planner_route.h"

namespace celeris::local {
    struct Projection {
        double s;
        double distance;
    };

    /*
        Owned rear-axle polyline in X/Z metres. Arc length increases in travel
        order, including in reverse. Each nonzero edge takes its arrival
        point's direction. A change of sign creates a new leg at the shared
        vertex. At least one edge, finite poses and representable lengths
        are required. Invalid paths and query arguments throw invalid_argument.

        A crossing has a separate arc coordinate for each visit. The caller
        supplies a contiguous interval reachable from the previous projection,
        both for the measured position and for each simulated step. A query
        never searches outside that interval or chooses a new leg. Geometric
        crossings alone therefore do not create artificial braking targets.
    */
    class Route {
    public:
        explicit Route(std::span<const planning::PathPoint> path);

        [[nodiscard]]
        std::size_t leg_count() const noexcept;

        [[nodiscard]]
        double length() const noexcept;

        [[nodiscard]]
        int direction(std::size_t leg) const;

        [[nodiscard]]
        double begin(std::size_t leg) const;

        [[nodiscard]]
        double end(std::size_t leg) const;

        [[nodiscard]]
        glm::dvec2 position(double s) const;

        /*
            Finite queries are clamped to the route. Bounds must be ordered.
            Minimize Euclidean distance on the clipped edges, preferring the
            earliest s on ties. Costs O(log N + K) for K edges in the window.
        */
        [[nodiscard]]
        Projection project(glm::dvec2 point, double min_s, double max_s) const;

    private:
        struct Edge {
            double begin;
            double end;
            glm::dvec2 start;
            glm::dvec2 finish;
            glm::dvec2 tangent;

            [[nodiscard]]
            glm::dvec2 position(double s) const noexcept;
        };

        struct Leg {
            double begin;
            double end;
            int direction;
        };

        std::vector<Edge> m_edges;
        std::vector<Leg> m_legs;

        [[nodiscard]]
        std::vector<Edge>::const_iterator edge_at(double s) const;
    };
}
