#pragma once

#include <glm/vec3.hpp>

class Camera;
class Transform;

struct NonholonomicPos {
    glm::vec3 pos{0.0f};
    float theta = 0.0f;
    int dubins_segment_id = 1;

    float steer = 0.0f;
    float dir = 1.0f;

    static NonholonomicPos from_transform(const Transform& transform);

    static bool from_camera(const Camera& camera, NonholonomicPos& output);
};

enum class Steering : int {
    LEFT = -1,
    RIGHT = 1,
    STRAIGHT = 0
};

enum class Gear : int {
    FORWARD = 1,
    BACKWARD = -1
};

class NonholonomicPathElement {
public:
    float dist = 0.0f;
    Steering steering = Steering::STRAIGHT;
    Gear gear = Gear::FORWARD;

    NonholonomicPathElement(
        float distance = 0.0f,
        Steering steering = Steering::STRAIGHT,
        Gear gear = Gear::FORWARD)
        :   dist(distance),
            steering(steering),
            gear(gear)
    {
        if (dist < 0.0f) {
            dist = -dist;
            reverse_gear();
        }
    }

    void reverse_steering() {
        if (steering == Steering::LEFT) {
            steering = Steering::RIGHT;
        } else if (steering == Steering::RIGHT) {
            steering = Steering::LEFT;
        }
    }

    void reverse_gear() {
        gear = gear == Gear::FORWARD ? Gear::BACKWARD : Gear::FORWARD;
    }
};
