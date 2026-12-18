#pragma once

#include "vehicle_geometry.h"

#include "odometry/odometry.h"
#include "../renderer/scene_object.h"
#include "../renderer/render_object.h"
#include "../renderer/transform.h"

#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>

class MeshManager;
class MaterialInstanceManager;

class GazelleNext : public SceneObject {
public:
    float compartment_1_weight = 3.41f;
    float compartment_2_weight = 2.0f;
    float compartment_3_weight = 1.0f;
    float compartment_3_length = 1.5f;

    float compartment_1_top_height_from_rear_wheel_center = 2.30f;
    float compartment_2_top_height_from_rear_wheel_center = 1.70f;
    float compartment_3_top_height_from_rear_wheel_center = 0.70f;

    float wheel_depth = 0.2f;
    float connector_thickness = 0.8f;
    float connector_end_offset_from_car_front_portion = 0.0f;

    glm::vec3 lidar_scale = glm::vec3(0.2f, 0.1f, 0.2f);

    GazelleNext(
        MeshManager& mesh_manager,
        MaterialInstanceManager& material_instance_manager,
        const VehicleGeometry& vehicle_geometry,
        float skybox_exposure);

    GazelleNext(
        Mesh& cube,
        Mesh& cylinder,
        SlotPassInstance& pbr,
        const VehicleGeometry& vehicle_geometry,
        float skybox_exposure);

    // Virtual bicycle steering angle in radians, positive from +X toward +Z.
    void set_steering_angle(float angle);

    void update_layout();
    void set_rear_axle_position(const glm::vec3& position);
    void set_rear_axle_rotation(const glm::quat& rotation);
    void set_rear_axle_transform(const Transform& rear_axle_transform);

    // The origin is midway between wheel centres, one radius above the contact plane.
    void set_rear_axle_center_transform(const Transform& center);

    void set_lidar_position(const glm::vec3& position);
    void set_lidar_rotation(const glm::quat& rotation);
    void set_lidar_transform(const Transform& lidar_transform);
    void set_lidar_transform(const Odometry& odometry);

    glm::vec3 rear_axle_world_offset() const;
    glm::vec3 lidar_world_offset() const;

    const SceneObject& lidar_mount() const noexcept;

    glm::mat4 zero_lidar_transform() const;
    glm::mat4 mid_rear_axes_to_lidar_transform() const; 

private:
    glm::vec3 rear_axle_bottom_offset() const;
    glm::quat parent_rotation_from_lidar_mount_rotation(const glm::quat& lidar_rotation) const;

    VehicleGeometry m_vehicle_geometry;

    RenderObject m_compartment_1;
    RenderObject m_compartment_2;
    RenderObject m_compartment_connector;
    RenderObject m_compartment_3;

    RenderObject m_left_rear_wheel;
    RenderObject m_right_rear_wheel;
    RenderObject m_left_front_wheel;
    RenderObject m_right_front_wheel;

    SceneObject m_lidar_mount;
    RenderObject m_lidar;
};
