#include "route.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <glm/geometric.hpp>

namespace celeris::local {
    namespace {
        bool finite_point(glm::dvec2 point) {
            return std::isfinite(point.x) && std::isfinite(point.y);
        }
    }

    Route::Route(std::span<const planning::PathPoint> path) {
        m_edges.reserve(path.size());
        double s = 0.0;
        for (std::size_t i = 0; i < path.size(); ++i) {
            const auto& pose = path[i].pose;
            if (!finite_point(pose.position) || !std::isfinite(pose.heading)) {
                throw std::invalid_argument("Route contains a non-finite pose");
            }
            if (i == 0 || pose.position == path[i - 1].pose.position) {
                continue;
            }

            const auto start = path[i - 1].pose.position;
            const auto delta = pose.position - start;
            const double distance = std::hypot(delta.x, delta.y);
            const double next = s + distance;
            if (!std::isfinite(next) || next <= s) {
                throw std::invalid_argument("Route length cannot represent this edge");
            }

            const int gear = path[i].direction;
            if (gear != 1 && gear != -1) {
                throw std::invalid_argument("Route direction must be +1 or -1");
            }
            if (m_legs.empty() || m_legs.back().direction != gear) {
                m_legs.push_back({s, next, gear});
            } else {
                m_legs.back().end = next;
            }

            m_edges.push_back({s, next, start, pose.position, delta / distance});
            s = next;
        }
        if (m_edges.empty()) {
            throw std::invalid_argument("Route requires at least one nonzero edge");
        }
    }

    std::size_t Route::leg_count() const noexcept {
        return m_legs.size();
    }

    double Route::length() const noexcept {
        return m_edges.back().end;
    }

    int Route::direction(std::size_t leg) const {
        return m_legs.at(leg).direction;
    }

    double Route::begin(std::size_t leg) const {
        return m_legs.at(leg).begin;
    }

    double Route::end(std::size_t leg) const {
        return m_legs.at(leg).end;
    }

    std::vector<Route::Edge>::const_iterator Route::edge_at(double s) const {
        return std::ranges::lower_bound(m_edges, s, {}, &Edge::end);
    }

    glm::dvec2 Route::Edge::position(double s) const noexcept {
        if (s <= begin) {
            return start;
        }
        if (s >= end) {
            return finish;
        }
        return start + (s - begin) * tangent;
    }

    glm::dvec2 Route::position(double s) const {
        if (!std::isfinite(s)) {
            throw std::invalid_argument("Non-finite route coordinate");
        }
        s = std::clamp(s, 0.0, length());
        return edge_at(s)->position(s);
    }

    Projection Route::project(glm::dvec2 point, double min_s, double max_s) const {
        if (!finite_point(point) || !std::isfinite(min_s) || !std::isfinite(max_s) ||
            min_s > max_s) {
            throw std::invalid_argument("Invalid route projection window or position");
        }

        min_s = std::clamp(min_s, 0.0, length());
        max_s = std::clamp(max_s, 0.0, length());
        // A diagonal and a straight edge may yield slightly different zero
        // distances at a crossing after converting through global arc length.
        const double scale = std::max({std::abs(point.x), std::abs(point.y), max_s});
        const double roundoff = 8.0 * std::numeric_limits<double>::epsilon() * scale;
        Projection best{min_s, std::numeric_limits<double>::infinity()};
        for (auto it = edge_at(min_s); it != m_edges.end() && it->begin <= max_s; ++it) {
            const double offset = glm::dot(point - it->start, it->tangent);
            const double s = std::clamp(
                it->begin + offset,
                std::max(min_s, it->begin),
                std::min(max_s, it->end)
            );
            const auto error = point - it->position(s);
            const double distance = std::hypot(error.x, error.y);
            if (best.distance - distance > roundoff) {
                best = {s, distance};
            }
        }
        if (!std::isfinite(best.distance)) {
            throw std::invalid_argument("Route projection exceeds the coordinate range");
        }
        return best;
    }
}
