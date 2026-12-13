#pragma once

#include "utility/robot/armor.hpp"

#include <algorithm>
#include <eigen3/Eigen/Geometry>

namespace rmcs::util {

struct ArmorVisibility {
    bool left  = false;
    bool right = false;

    constexpr auto full() const noexcept -> bool { return left && right; }
    constexpr auto any() const noexcept -> bool { return left || right; }
};

inline auto armor_visibility(const Armor3d& armor, const Eigen::Vector3d& camera_position,
    double full_max, double part_max) noexcept -> ArmorVisibility {
    const auto orientation = armor.orientation.make<Eigen::Quaterniond>();
    const auto position    = armor.translation.make<Eigen::Vector3d>();

    const auto armor_face = Eigen::Vector3d { -(orientation * Eigen::Vector3d::UnitX()) };
    const auto to_camera  = Eigen::Vector3d { camera_position - position };
    const auto distance   = to_camera.norm();
    if (distance <= 1e-9) return { };
    const auto armor_to_cam = Eigen::Vector3d { to_camera / distance };

    const auto yaw = std::acos(std::clamp(armor_face.dot(armor_to_cam), -1.0, 1.0));
    if (yaw >= part_max) return { };
    if (yaw < full_max) return { .left = true, .right = true };

    // 侧视时仅靠近相机的单侧灯条可见：left (2*i) 位于板局部 +Y 侧，right (2*i+1) 位于 -Y 侧
    const auto y_axis    = Eigen::Vector3d { orientation * Eigen::Vector3d::UnitY() };
    const auto on_plus_y = armor_to_cam.dot(y_axis) > 0.0;
    return { .left = on_plus_y, .right = !on_plus_y };
}

}
