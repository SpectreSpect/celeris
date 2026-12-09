#include "kinematic_path.h"

#include <cmath>

#include "../camera/camera.h"
#include "../renderer/transform.h"

NonholonomicPos NonholonomicPos::from_transform(const Transform& transform) {
    const auto rotation = glm::normalize(transform.rotation);
    const auto forward = rotation * glm::vec3(1.0f, 0.0f, 0.0f);
    NonholonomicPos pose;
    pose.pos = transform.position;
    pose.theta = std::atan2(forward.z, forward.x);
    return pose;
}

bool NonholonomicPos::from_camera(const Camera& camera, NonholonomicPos& output) {
    const glm::vec3 horizontal_front(camera.front.x, 0.0f, camera.front.z);
    if (glm::dot(horizontal_front, horizontal_front) == 0.0f) {
        return false;
    }

    output.pos = camera.position;
    output.theta = std::atan2(horizontal_front.z, horizontal_front.x);
    return true;
}
