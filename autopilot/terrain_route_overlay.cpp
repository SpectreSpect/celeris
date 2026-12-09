#include "terrain_route_overlay.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include "arrow.h"
#include "../renderer/lines/line_cloud.h"
#include "../renderer/lines/line_instance.h"
#include "../renderer/material_data_types.h"
#include "../renderer/static_mesh_data.h"

namespace {
    constexpr glm::vec4 explored(0.004f, 0.004f, 0.004f, 1.0f);
    constexpr glm::vec4 blocked(1.0f, 0.78f, 0.008f, 1.0f);
    constexpr glm::vec4 forward(1.0f, 0.016f, 0.012f, 1.0f);
    constexpr glm::vec4 reverse(0.016f, 0.11f, 1.0f, 1.0f);
    constexpr glm::vec4 lime(0.31f, 1.0f, 0.012f, 1.0f);
    constexpr glm::vec4 cyan(0.02f, 0.70f, 1.0f, 1.0f);
    constexpr glm::vec4 waypoint_color(0.42f, 0.93f, 1.0f, 1.0f);
    constexpr glm::vec4 start_color(0.119f, 0.580f, 1.0f, 1.0f);
    constexpr glm::vec4 goal_color(1.0f, 0.247f, 0.009f, 1.0f);

    glm::vec2 horizontal(glm::vec3 point) {
        return {point.x, point.z};
    }

    glm::vec3 at_height(glm::vec2 point, float height) {
        return {point.x, height, point.y};
    }

    using Segment = TerrainRouteOverlay::Segment;

    void append_trace_segments(
        TerrainRouteOverlay::Geometry& geometry,
        std::span<const TracedMotionSegment> samples)
    {
        for (const auto& segment : samples) {
            auto& group = segment.kind == MotionTraceKind::blocked
                ? geometry.blocked
                : geometry.explored;
            group.push_back({horizontal(segment.from), horizontal(segment.to)});
        }
    }

    void assign_guide(
        std::vector<Segment>& segments,
        std::span<const glm::ivec3> path,
        glm::vec3 voxel)
    {
        segments.clear();
        segments.reserve(path.size());
        for (std::size_t i = 1; i < path.size(); ++i) {
            const auto a = (glm::vec3(path[i - 1]) + 0.5f) * voxel;
            const auto b = (glm::vec3(path[i]) + 0.5f) * voxel;
            segments.push_back({horizontal(a), horizontal(b)});
        }
    }

    void assign_waypoints(std::vector<glm::vec2>& points, std::span<const NonholonomicPos> poses) {
        points.clear();
        points.reserve(poses.size());
        for (const auto& pose : poses) {
            points.push_back(horizontal(pose.pos));
        }
    }

    class Ground {
    public:
        Ground(const terrain::Settings& settings, glm::vec3 voxel, glm::dvec2 origin)
            :   m_settings(settings),
                m_voxel(voxel),
                m_base(glm::floor(origin / glm::dvec2(voxel.x, voxel.z))),
                m_fraction(origin / glm::dvec2(voxel.x, voxel.z) - m_base)
        {}

        glm::dvec2 cell_position(glm::vec2 local) const {
            return glm::dvec2(local) / glm::dvec2(m_voxel.x, m_voxel.z) + m_fraction;
        }

        float height(glm::ivec2 cell) {
            if (m_settings.projection == 1.0f) {
                return 0.0f;
            }
            const auto key = (std::uint64_t(std::uint32_t(cell.x)) << 32) | std::uint32_t(cell.y);
            const auto [it, inserted] = m_heights.try_emplace(key);
            if (inserted) {
                const auto world = (m_base + glm::dvec2(cell)) * glm::dvec2(m_voxel.x, m_voxel.z);
                it->second = terrain::surface_height(m_settings, world.x, world.y, m_voxel.y);
            }
            return it->second;
        }

        float height_at(glm::vec2 local) {
            return height(glm::ivec2(glm::floor(cell_position(local))));
        }

        void project(
            const Segment& segment,
            float lift,
            glm::vec4 color,
            std::vector<LineInstance>& lines)
        {
            if (segment.from == segment.to) {
                return;
            }

            const auto a = cell_position(segment.from);
            const auto b = cell_position(segment.to);
            glm::ivec2 cell(glm::floor(a));
            auto from = at_height(segment.from, height(cell) + lift);
            if (m_settings.projection != 1.0f && cell != glm::ivec2(glm::floor(b))) {
                const auto delta = b - a;
                const glm::ivec2 step(glm::sign(delta));
                constexpr double infinity = std::numeric_limits<double>::infinity();
                glm::dvec2 stride(infinity);
                glm::dvec2 next = stride;
                for (int axis = 0; axis < 2; ++axis) {
                    if (step[axis] != 0) {
                        stride[axis] = 1.0 / std::abs(delta[axis]);
                        const double edge = cell[axis] + (step[axis] > 0 ? 1.0 : 0.0);
                        next[axis] = (edge - a[axis]) / delta[axis];
                    }
                }

                // Follow upper faces through every crossed column, including vertical steps.
                const glm::ivec2 end(glm::floor(b));
                while (cell != end) {
                    const double tx = cell.x == end.x ? infinity : next.x;
                    const double tz = cell.y == end.y ? infinity : next.y;
                    const double t = std::min(tx, tz);
                    if (tx <= tz) {
                        cell.x += step.x;
                        next.x += stride.x;
                    }
                    if (tz <= tx) {
                        cell.y += step.y;
                        next.y += stride.y;
                    }
                    const float y = height(cell) + lift;
                    if (from.y != y) {
                        const float fraction = static_cast<float>(std::clamp(t, 0.0, 1.0));
                        const auto point = glm::mix(segment.from, segment.to, fraction);
                        const auto before = at_height(point, from.y);
                        const auto after = at_height(point, y);
                        if (before != from) {
                            lines.push_back({from, before, color});
                        }
                        lines.push_back({before, after, color});
                        from = after;
                    }
                }
            }

            const auto to = at_height(segment.to, from.y);
            if (from != to) {
                lines.push_back({from, to, color});
            }
        }

    private:
        const terrain::Settings& m_settings;
        glm::vec3 m_voxel;
        glm::dvec2 m_base;
        glm::dvec2 m_fraction;
        std::unordered_map<std::uint64_t, float> m_heights;
    };

    std::vector<InstanceBatch> make_batches(VulkanEngine& engine) {
        std::vector<InstanceBatch> batches;
        batches.reserve(engine.num_frames_in_flight());
        for (std::size_t i = 0; i < engine.num_frames_in_flight(); ++i) {
            batches.emplace_back(engine, 1, sizeof(LineInstance));
        }
        return batches;
    }

    class Layer {
    public:
        Layer(VulkanEngine& engine, Mesh& mesh, SlotPassInstance& material, float width, float lift)
            :   m_lift(lift),
                m_batches(make_batches(engine)),
                m_uploaded(m_batches.size(), 0),
                cloud(engine, mesh, material, m_batches.front())
        {
            cloud.set_material_data(LineMaterialData{glm::vec4(1.0f), width});
        }

        void begin_update(std::size_t count) {
            m_lines.clear();
            m_lines.reserve(count);
            std::fill(m_uploaded.begin(), m_uploaded.end(), 0);
        }

        void append(Ground& ground, std::span<const Segment> segments, glm::vec4 color) {
            for (const auto& segment : segments) {
                ground.project(segment, m_lift, color, m_lines);
            }
        }

        void set_polyline(Ground& ground, std::span<const glm::vec2> points, glm::vec4 color) {
            begin_update(points.size());
            for (std::size_t i = 1; i < points.size(); ++i) {
                ground.project({points[i - 1], points[i]}, m_lift, color, m_lines);
            }
        }

        void set_points(Ground& ground, std::span<const glm::vec2> points, glm::vec4 color) {
            begin_update(points.size());
            for (const auto& point : points) {
                const auto center = at_height(point, ground.height_at(point) + m_lift);
                // The line shader's square caps turn a zero-length segment into a screen-space dot.
                m_lines.push_back({center, center, color});
            }
        }

        void select_frame(std::size_t frame) {
            auto& buffer = m_batches[frame].buffer();
            auto& uploaded = m_uploaded[frame];
            if (m_lines.size() > std::numeric_limits<std::uint32_t>::max()) {
                throw std::length_error("Too many path overlay line instances");
            }
            const VkDeviceSize bytes = m_lines.size() * sizeof(LineInstance);
            if (bytes > buffer.size()) {
                buffer.ensure_capacity(std::max(bytes, buffer.size() + buffer.size() / 2));
                uploaded = 0;
            }
            if (uploaded < m_lines.size()) {
                // This frame's fence has signalled. Other frame buffers may still be in use.
                const auto tail = std::span<const LineInstance>(m_lines).subspan(uploaded);
                buffer.upload(tail, uploaded * sizeof(LineInstance));
                uploaded = m_lines.size();
            }
            cloud.set_instance_view(InstanceBufferView(
                buffer,
                static_cast<std::uint32_t>(m_lines.size()),
                sizeof(LineInstance)
            ));
        }

    private:
        float m_lift;
        std::vector<InstanceBatch> m_batches;
        std::vector<std::size_t> m_uploaded;
        std::vector<LineInstance> m_lines;

    public:
        LineCloud cloud;
    };

    class Marker {
    public:
        Marker(VulkanEngine& engine, Mesh& mesh, SlotPassInstance& material, glm::vec4 color)
            :   arrow(
                    engine,
                    mesh,
                    material,
                    color,
                    3.5f,
                    4.5f,
                    glm::vec3(0),
                    glm::vec3(1, 0, 0),
                    1.15f,
                    glm::radians(32.0f))
        {
            arrow.visible = false;
        }

        void set(std::optional<NonholonomicPos> pose, glm::dvec2 origin) {
            arrow.visible = pose.has_value();
            if (pose) {
                position = origin + glm::dvec2(horizontal(pose->pos));
                heading = pose->theta;
            }
        }

        void refresh(const terrain::Settings& settings, glm::vec3 voxel, glm::dvec2 origin) {
            if (!arrow.visible) {
                return;
            }
            Ground ground(settings, voxel, position);
            const glm::vec2 heading_axis(std::cos(heading), std::sin(heading));
            const glm::vec2 nose = heading_axis * arrow.length();
            const auto base = ground.height_at({0, 0});
            const auto tip = ground.height_at(nose);
            float clearance = 0.45f;
            std::vector<LineInstance> shaft;
            ground.project({{}, nose}, 0, glm::vec4(1), shaft);
            for (const auto& step : shaft) {
                for (const auto& point : {step.p0, step.p1}) {
                    const float t = glm::dot(horizontal(point), heading_axis) / arrow.length();
                    const float above = point.y - glm::mix(base, tip, t);
                    clearance = std::max(clearance, above + 0.45f);
                }
            }
            const auto local = glm::vec2(position - origin);
            arrow.set_position(at_height(local, base + clearance));
            const float pitch = std::atan2(tip - base, arrow.length());
            arrow.transform.rotation = glm::angleAxis(-heading, glm::vec3(0, 1, 0)) *
                glm::angleAxis(pitch, glm::vec3(0, 0, 1));
            arrow.transform.scale.x = std::hypot(arrow.length(), tip - base) / arrow.length();
        }

        Arrow arrow;

    private:
        glm::dvec2 position{};
        float heading = 0;
    };
}

struct TerrainRouteOverlay::State {
    State(VulkanEngine& owner, Mesh& mesh, SlotPassInstance& material, glm::vec3 size)
        :   engine(owner),
            voxel(size),
            trace(owner, mesh, material, 1.6f, 0.09f),
            guide(owner, mesh, material, 8.5f, 0.16f),
            reference(owner, mesh, material, 5.5f, 0.19f),
            route(owner, mesh, material, 3.5f, 0.23f),
            waypoints(owner, mesh, material, 9.0f, 0.30f),
            start(owner, mesh, material, start_color),
            goal(owner, mesh, material, goal_color)
    {
        if (!(voxel.x > 0 && voxel.y > 0 && voxel.z > 0) ||
            !std::isfinite(voxel.x) || !std::isfinite(voxel.y) || !std::isfinite(voxel.z)) {
            throw std::invalid_argument("Path overlay needs positive finite voxel dimensions");
        }
        paths.add_child(trace.cloud);
        paths.add_child(guide.cloud);
        paths.add_child(reference.cloud);
        paths.add_child(route.cloud);
        paths.add_child(waypoints.cloud);
    }

    Ground& ground() {
        if (!cached_ground) {
            cached_ground.emplace(settings, voxel, request_origin);
        }
        return *cached_ground;
    }

    void set_request_origin(glm::dvec2 origin) {
        if (request_origin != origin) {
            request_origin = origin;
            cached_ground.reset();
        }
    }

    void reproject_reference() {
        auto& surface = ground();
        if (segments.connect_waypoints) {
            reference.set_polyline(surface, segments.waypoints, cyan);
        } else {
            reference.begin_update(0);
        }
        waypoints.set_points(surface, segments.waypoints, waypoint_color);
    }

    void reproject() {
        auto& surface = ground();
        trace.begin_update(segments.explored.size() + segments.blocked.size());
        trace.append(surface, segments.blocked, blocked);
        trace.append(surface, segments.explored, explored);

        guide.begin_update(segments.guide.size());
        guide.append(surface, segments.guide, lime);

        route.begin_update(segments.forward.size() + segments.reverse.size());
        route.append(surface, segments.forward, forward);
        route.append(surface, segments.reverse, reverse);
        reproject_reference();
    }

    void reposition() {
        paths.transform.position = at_height(glm::vec2(request_origin - render_origin), 0);
        start.refresh(settings, voxel, render_origin);
        goal.refresh(settings, voxel, render_origin);
    }

    VulkanEngine& engine;
    glm::vec3 voxel;
    terrain::Settings settings;
    glm::dvec2 request_origin{};
    glm::dvec2 render_origin{};
    std::optional<Ground> cached_ground;
    Geometry segments;
    SceneObject paths;
    Layer trace;
    Layer guide;
    Layer reference;
    Layer route;
    Layer waypoints;
    Marker start;
    Marker goal;
};

TerrainRouteOverlay::TerrainRouteOverlay(
    VulkanEngine& engine,
    Mesh& line_quad,
    SlotPassInstance& line_material,
    glm::vec3 voxel_size)
    :   m_state(std::make_unique<State>(engine, line_quad, line_material, voxel_size))
{
    add_child(m_state->paths);
    add_child(m_state->start.arrow);
    add_child(m_state->goal.arrow);
}

TerrainRouteOverlay::~TerrainRouteOverlay() noexcept = default;

Mesh TerrainRouteOverlay::create_line_quad(VulkanEngine& engine) {
    auto& vertices = StaticMeshData::line_quad_vertices;
    auto& indices = StaticMeshData::line_quad_indices;
    VulkanResourceLoader loader(engine, Utils::size_bytes(vertices) + Utils::size_bytes(indices));
    return Mesh(
        engine,
        loader,
        vertices.data(),
        Utils::size_bytes(vertices),
        indices.data(),
        Utils::size_bytes(indices)
    );
}

void TerrainRouteOverlay::set_terrain(const terrain::Settings& settings, glm::dvec2 render_origin) {
    const bool height_changed = !settings.same_height_field(m_state->settings);
    m_state->settings = settings;
    if (!height_changed && render_origin == m_state->render_origin) {
        return;
    }
    m_state->render_origin = render_origin;
    if (height_changed) {
        m_state->cached_ground.reset();
        m_state->reproject();
    }
    m_state->reposition();
}

void TerrainRouteOverlay::set_start(std::optional<NonholonomicPos> pose, glm::dvec2 pose_origin) {
    m_state->start.set(pose, pose_origin);
    m_state->start.refresh(m_state->settings, m_state->voxel, m_state->render_origin);
}

void TerrainRouteOverlay::set_goal(std::optional<NonholonomicPos> pose, glm::dvec2 pose_origin) {
    m_state->goal.set(pose, pose_origin);
    m_state->goal.refresh(m_state->settings, m_state->voxel, m_state->render_origin);
}

void TerrainRouteOverlay::set_segments(Geometry segments, glm::dvec2 request_origin) {
    m_state->segments = std::move(segments);
    m_state->set_request_origin(request_origin);
    m_state->reproject();
    m_state->reposition();
}

void TerrainRouteOverlay::begin_search(glm::dvec2 request_origin) {
    clear_result();
    m_state->set_request_origin(request_origin);
    m_state->reposition();
}

void TerrainRouteOverlay::append_motion_trace(std::span<const TracedMotionSegment> new_segments) {
    if (new_segments.empty()) {
        return;
    }
    auto& geometry = m_state->segments;
    const auto old_explored = geometry.explored.size();
    const auto old_blocked = geometry.blocked.size();
    append_trace_segments(geometry, new_segments);

    auto& ground = m_state->ground();
    const auto new_blocked = std::span<const Segment>(geometry.blocked).subspan(old_blocked);
    m_state->trace.append(ground, new_blocked, blocked);
    const auto new_explored = std::span<const Segment>(geometry.explored).subspan(old_explored);
    m_state->trace.append(ground, new_explored, explored);
}

void TerrainRouteOverlay::set_guide_path(std::span<const glm::ivec3> path) {
    auto& guide = m_state->segments.guide;
    assign_guide(guide, path, m_state->voxel);
    m_state->guide.begin_update(guide.size());
    m_state->guide.append(m_state->ground(), guide, lime);
}

void TerrainRouteOverlay::set_reference_waypoints(
    std::span<const NonholonomicPos> waypoints,
    ReferencePathMode mode)
{
    auto& segments = m_state->segments;
    assign_waypoints(segments.waypoints, waypoints);
    segments.connect_waypoints = mode == ReferencePathMode::unimpended;
    m_state->reproject_reference();
}

void TerrainRouteOverlay::set_result(
    const PathPlanner::PathPlannerResult& result,
    glm::dvec2 request_origin,
    ReferencePathMode mode)
{
    set_segments(geometry(result, mode), request_origin);
}

TerrainRouteOverlay::Geometry TerrainRouteOverlay::geometry(
    const PathPlanner::PathPlannerResult& result,
    ReferencePathMode mode) const
{
    Geometry segments;
    append_trace_segments(segments, result.motion_trace.segments);
    assign_guide(segments.guide, result.plain_astar_path.path, m_state->voxel);
    assign_waypoints(segments.waypoints, result.unimpended_path);
    segments.connect_waypoints = mode == ReferencePathMode::unimpended;

    const auto& chosen = result.nonholonomic_astar_path;
    for (std::size_t i = 1; i < chosen.size(); ++i) {
        auto& group = chosen[i].dir < 0 ? segments.reverse : segments.forward;
        group.push_back({horizontal(chosen[i - 1].pos), horizontal(chosen[i].pos)});
    }
    return segments;
}

TerrainRouteOverlay::Geometry TerrainRouteOverlay::geometry(
    std::span<const planning::PathPoint> route)
{
    Geometry segments;
    for (std::size_t i = 1; i < route.size(); ++i) {
        auto& group = route[i].direction < 0 ? segments.reverse : segments.forward;
        group.push_back({
            glm::vec2(route[i - 1].pose.position),
            glm::vec2(route[i].pose.position)
        });
    }
    return segments;
}

void TerrainRouteOverlay::clear_result() {
    m_state->segments.explored.clear();
    m_state->segments.blocked.clear();
    m_state->segments.guide.clear();
    m_state->segments.forward.clear();
    m_state->segments.reverse.clear();
    m_state->segments.waypoints.clear();
    m_state->segments.connect_waypoints = false;
    m_state->trace.begin_update(0);
    m_state->guide.begin_update(0);
    m_state->reference.begin_update(0);
    m_state->route.begin_update(0);
    m_state->waypoints.begin_update(0);
    m_state->cached_ground.reset();
}

void TerrainRouteOverlay::render(Renderer&, VulkanCommandBuffer&, const glm::mat4&) {
    const auto frame = m_state->engine.current_frame();
    m_state->trace.select_frame(frame);
    m_state->guide.select_frame(frame);
    m_state->reference.select_frame(frame);
    m_state->route.select_frame(frame);
    m_state->waypoints.select_frame(frame);
}
