#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "autopilot/celeris/blocks/point_map_block.h"
#include "autopilot/terrain_route_overlay.h"
#include "managers/compute_pass_manager.h"
#include "managers/material_manager.h"
#include "managers/shader_manager.h"
#include "renderer/lighting_system/lighting_system.h"
#include "renderer/material_data_types.h"
#include "renderer/point_cloud/gicp/gicp_pass.h"
#include "renderer/point_cloud/gicp/voxel_map_point_inserter.h"
#include "renderer/point_cloud/gicp/voxel_map_point_reseter.h"
#include "renderer/point_cloud/gicp/voxel_point_map.h"
#include "renderer/point_cloud/point_cloud.h"
#include "renderer/point_cloud/point_cloud_preprocessor.h"
#include "renderer/point_cloud/point_instance.h"
#include "renderer/resources/frame_resources.h"
#include "vulkan_self/vulkan_engine.h"

namespace {
    using Clock = std::chrono::steady_clock;
    namespace fs = std::filesystem;

    // Webots uses Z up. Celeris uses Y up.
    constexpr glm::mat3 webots_to_celeris{
        {1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, -1.0f},
        {0.0f, 1.0f, 0.0f}
    };

    struct Pose {
        glm::vec3 position{};
        glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};
    };

    struct Frame {
        uint32_t index{};
        uint64_t time_ns{};
        Pose truth;
        uint32_t width{};
        uint32_t height{};
        fs::path point_file;
    };

    struct Condition {
        const char* name;
        float noise_std_m;
        uint32_t dropped_column_step;
    };

    constexpr std::array conditions{
        Condition{"nominal", 0.0f, 0},
        Condition{"range_noise", 0.02f, 0},
        Condition{"missing_rays", 0.0f, 4}
    };

    std::vector<Frame> read_frames(const fs::path& manifest) {
        std::ifstream input(manifest);
        std::string line;
        if (!std::getline(input, line)) {
            throw std::runtime_error("Cannot read scan manifest.");
        }

        std::vector<Frame> frames;
        while (std::getline(input, line)) {
            std::replace(line.begin(), line.end(), ',', ' ');
            std::istringstream row(line);
            Frame frame;
            glm::mat3 rotation(1.0f);
            std::string file;
            row >> frame.index >> frame.time_ns;
            row >> frame.truth.position.x >> frame.truth.position.y >> frame.truth.position.z;
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    row >> rotation[c][r];
                }
            }
            row >> frame.width >> frame.height >> file;
            if (!row || frame.width < 2 || frame.height < 2 ||
                frame.width > 4096 || frame.height > 256 ||
                (!frames.empty() && frame.time_ns <= frames.back().time_ns)) {
                throw std::runtime_error("Invalid scan manifest row.");
            }
            frame.truth.position = webots_to_celeris * frame.truth.position;
            frame.truth.rotation = glm::normalize(glm::quat_cast(
                webots_to_celeris * rotation * glm::transpose(webots_to_celeris)
            ));
            frame.point_file = manifest.parent_path() / file;
            frames.push_back(std::move(frame));
        }

        if (frames.size() < 2) {
            throw std::runtime_error("Registration replay requires at least two scans.");
        }
        return frames;
    }

    struct Points {
        std::vector<PointInstance> organized;
        uint32_t usable_count = 0;
    };

    Points read_points(const Frame& frame, const Condition& condition) {
        static_assert(std::endian::native == std::endian::little);
        static_assert(sizeof(float) == 4 && sizeof(std::array<float, 3>) == 12);
        std::ifstream input(frame.point_file, std::ios::binary);
        uint32_t count = 0;
        if (!input.read(reinterpret_cast<char*>(&count), sizeof(count)) ||
            count != frame.width * frame.height) {
            throw std::runtime_error("Unexpected point count in " + frame.point_file.string());
        }

        std::vector<std::array<float, 3>> raw(count);
        if (!input.read(reinterpret_cast<char*>(raw.data()), raw.size() * sizeof(raw[0]))) {
            throw std::runtime_error("Truncated scan file " + frame.point_file.string());
        }

        std::mt19937 random(84311u + frame.index);
        std::normal_distribution<float> gaussian;
        const float invalid = std::numeric_limits<float>::quiet_NaN();
        Points result;
        result.organized.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            const auto& xyz = raw[i];
            const bool dropped = condition.dropped_column_step > 0 &&
                (i % frame.width) % condition.dropped_column_step == 0;
            const bool finite = std::isfinite(xyz[0]) &&
                std::isfinite(xyz[1]) &&
                std::isfinite(xyz[2]);
            glm::vec3 point(invalid);
            if (!dropped && finite) {
                point = webots_to_celeris * glm::vec3(xyz[0], xyz[1], xyz[2]);
                const float range = glm::length(point);
                if (condition.noise_std_m > 0 && range > 0) {
                    point *= 1.0f + condition.noise_std_m * gaussian(random) / range;
                }
                if (glm::dot(point, point) >= 16.0f) {
                    ++result.usable_count;
                }
            }
            result.organized.push_back({glm::vec4(point, 1.0f), glm::vec4(1.0f)});
        }
        return result;
    }

    Window make_window(GlfwContext& glfw) {
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        return Window(glfw, 96, 96, "Celeris registration benchmark");
    }

    double orientation_error_deg(const Pose& a, const Pose& b) {
        const glm::dquat delta = glm::normalize(
            glm::inverse(glm::dquat(a.rotation)) * glm::dquat(b.rotation)
        );
        const double magnitude = glm::length(glm::dvec3(delta.x, delta.y, delta.z));
        return glm::degrees(2.0 * std::atan2(magnitude, std::abs(delta.w)));
    }

    void write_pose(std::ostream& out, const Pose& pose) {
        out << ',' << pose.position.x << ',' << pose.position.y << ',' << pose.position.z
            << ',' << pose.rotation.w << ',' << pose.rotation.x << ',' << pose.rotation.y
            << ',' << pose.rotation.z;
    }

    class Replay {
    public:
        void run(const std::vector<Frame>& frames, const Condition& condition, std::ostream& out) {
            m_reseter.reset(m_map);
            Pose estimate = frames.front().truth;
            for (const Frame& frame : frames) {
                const Pose guess = estimate;
                const auto points = read_points(frame, condition);
                const auto count = static_cast<uint32_t>(points.organized.size());
                PointCloud cloud(m_engine, m_mesh, m_material, count);
                cloud.set_points(points.organized);
                cloud.transform.position = guess.position;
                cloud.transform.rotation = guess.rotation;
                auto normals = VulkanBuffer::create_host_visible_storage_buffer(
                    m_engine, count * sizeof(glm::vec4)
                );
                m_preprocessor.remove_points_near_origin(cloud.instance_buffer(), count);
                m_preprocessor.get_normals_from_webots_lidar_point_cloud(
                    cloud.instance_buffer(), normals, count, frame.height
                );

                const bool fitted = m_map.map_point_count() != 0;
                const auto start = Clock::now();
                double residual = 0.0;
                if (fitted) {
                    residual = m_gicp.fit(m_map, cloud, normals, m_defaults.max_gicp_iterations);
                }
                const auto fit_ms = std::chrono::duration<double, std::milli>(Clock::now() - start);
                estimate = {cloud.transform.position, cloud.transform.rotation};
                m_inserter.insert(m_map, cloud, normals);

                if (m_map.map_point_count() == 0) {
                    throw std::runtime_error("The scan produced an empty registration map.");
                }
                out << condition.name << ',' << frame.index << ',' << frame.time_ns << ','
                    << count << ',' << points.usable_count << ',' << m_map.map_point_count() << ','
                    << fitted << ',' << (fitted && std::isfinite(residual) && residual < 9999.0)
                    << ',' << residual << ',' << fit_ms.count();
                write_pose(out, frame.truth);
                write_pose(out, guess);
                write_pose(out, estimate);
                out << ',' << glm::distance(estimate.position, frame.truth.position)
                    << ',' << orientation_error_deg(estimate, frame.truth)
                    << ',' << glm::distance(guess.position, frame.truth.position)
                    << ',' << orientation_error_deg(guess, frame.truth) << '\n';
            }
        }

    private:
        GlfwContext m_glfw;
        Window m_window = make_window(m_glfw);
        VulkanEngine m_engine{m_glfw, m_window, QueueRequest{
            .compute_count = 1,
            .graphics_requires_compute = true
        }};
        ShaderManager m_shaders{m_engine.device()};
        ComputePassManager m_compute{m_engine.device(), m_shaders};
        LightingSystem m_lighting{m_engine, m_compute};
        FrameResources m_frames{m_engine, m_lighting, m_engine.num_frames_in_flight()};
        MaterialManager m_materials{m_engine, m_shaders, m_frames};
        SlotPassInstance m_material{
            m_engine, m_materials.descriptor_pool(), m_materials.point_mp,
            sizeof(UnlitMaterialData), 1
        };
        Mesh m_mesh = TerrainRouteOverlay::create_line_quad(m_engine);
        PointCloudPreprocessor m_preprocessor{
            m_engine.device(), m_engine.compute_queue(), m_compute
        };
        PointMapBlock::Desc m_defaults{};
        VoxelPointMap m_map{m_engine, m_defaults.hash_table_slots, m_defaults.max_points};
        VoxelMapPointReseter m_reseter{m_engine, m_compute};
        VoxelMapPointInserter m_inserter{m_engine, m_compute};
        GICPPass m_gicp{m_engine, m_compute};
    };
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: registration_benchmark ground_truth.csv estimates.csv\n";
        return 2;
    }

    try {
        const auto frames = read_frames(argv[1]);
        std::ofstream out(argv[2]);
        if (!out) {
            throw std::runtime_error("Cannot create the registration CSV.");
        }

        out << "condition,frame,time_ns,points,usable_returns,map_points,fitted,fit_ok,"
            << "internal_residual,fit_ms,"
            << "truth_x,truth_y,truth_z,truth_qw,truth_qx,truth_qy,truth_qz,"
            << "guess_x,guess_y,guess_z,guess_qw,guess_qx,guess_qy,guess_qz,"
            << "estimate_x,estimate_y,estimate_z,estimate_qw,estimate_qx,estimate_qy,estimate_qz,"
            << "translation_error_m,orientation_error_deg,"
            << "guess_error_m,guess_orientation_error_deg\n";
        out << std::setprecision(9);
        Replay replay;
        for (const auto& condition : conditions) {
            replay.run(frames, condition, out);
        }
        out.close();
        if (!out) {
            throw std::runtime_error("Cannot write the registration CSV.");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
