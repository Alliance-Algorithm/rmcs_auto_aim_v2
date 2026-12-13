#include "outpost_layout.hpp"

#include "utility/math/angle.hpp"
#include "utility/robot/constant.hpp"

#include <eigen3/Eigen/Geometry>

using namespace rmcs;

namespace {

constexpr auto kAngleStep = 2.0 * std::numbers::pi / OutpostLayout::kPlateCount;

struct ArmorPose {
    Eigen::Vector3d translation;
    Eigen::Quaterniond orientation;
};

auto compute_armor_poses(const OutpostLayout::Input& input)
    -> std::array<ArmorPose, OutpostLayout::kPlateCount> {
    const auto center = input.center.make<Eigen::Vector3d>();
    auto poses        = std::array<ArmorPose, OutpostLayout::kPlateCount> { };

    for (int i = 0; i < OutpostLayout::kPlateCount; ++i) {
        const auto [delta_yaw, delta_z] = OutpostLayout::offset(i, input.reference_index);
        const auto angle                = input.yaw + delta_yaw;

        // 装甲板局部 +X 轴约定指向旋转中心（背面），因此绕 Z 轴需多转 π
        const auto orientation = Eigen::Quaterniond {
            Eigen::AngleAxisd { angle + std::numbers::pi, Eigen::Vector3d::UnitZ() }
                * Eigen::AngleAxisd { kPredictedOutpostArmorPitch, Eigen::Vector3d::UnitY() },
        };
        const auto translation = Eigen::Vector3d {
            center.x() + kOutpostRadius * std::cos(angle),
            center.y() + kOutpostRadius * std::sin(angle),
            center.z() + delta_z,
        };
        poses[static_cast<std::size_t>(i)] = ArmorPose {
            .translation = translation,
            .orientation = orientation,
        };
    }
    return poses;
}

} // namespace

auto OutpostLayout::offset(int index, int reference_index) noexcept -> std::pair<double, double> {
    const auto diff = static_cast<double>(index - reference_index);
    return { diff * kAngleStep, -diff * kOutpostArmorHeightStep };
}

auto OutpostLayout::from_armor(const Armor3d& armor, int reference_index) noexcept -> Input {
    const auto orientation     = armor.orientation.make<Eigen::Quaterniond>();
    const auto translation     = armor.translation.make<Eigen::Vector3d>();
    const auto armor_to_center = Eigen::Vector3d {
        Eigen::AngleAxisd { -kPredictedOutpostArmorPitch, orientation * Eigen::Vector3d::UnitY() }
            * (orientation * Eigen::Vector3d::UnitX()),
    };
    const auto yaw = util::normalize_angle(std::atan2(-armor_to_center.y(), -armor_to_center.x()));
    const auto center = Eigen::Vector3d {
        translation.x() - kOutpostRadius * std::cos(yaw),
        translation.y() - kOutpostRadius * std::sin(yaw),
        translation.z(),
    };
    return Input {
        .center          = Translation { center },
        .yaw             = yaw,
        .reference_index = reference_index,
        .genre           = armor.genre,
        .color           = armor.color,
    };
}

auto OutpostLayout::solve_armors() const -> std::array<Armor3d, kPlateCount> {
    const auto poses = compute_armor_poses(input);
    auto result      = std::array<Armor3d, kPlateCount> { };

    for (int i = 0; i < kPlateCount; ++i) {
        const auto& pose                    = poses[static_cast<std::size_t>(i)];
        result[static_cast<std::size_t>(i)] = Armor3d {
            .genre       = input.genre,
            .color       = input.color,
            .id          = i,
            .translation = Translation { pose.translation },
            .orientation = Orientation { pose.orientation },
        };
    }
    return result;
}

auto OutpostLayout::solve_lightbars() const -> std::array<Lightbar3d, kBarCount> {
    const auto poses    = compute_armor_poses(input);
    const auto is_large = DeviceIds::kLargeArmor().contains(input.genre);
    const auto half_w   = (is_large ? kLargeArmorWidth : kSmallArmorWidth) * 0.5;
    const auto half_h   = kLightBarHeight * 0.5;

    auto result = std::array<Lightbar3d, kBarCount> { };
    for (int i = 0; i < kPlateCount; ++i) {
        const auto& pose  = poses[static_cast<std::size_t>(i)];
        const auto y_axis = Eigen::Vector3d { pose.orientation * Eigen::Vector3d::UnitY() };
        const auto z_axis = Eigen::Vector3d { pose.orientation * Eigen::Vector3d::UnitZ() };

        const auto left_center  = Eigen::Vector3d { pose.translation + y_axis * half_w };
        const auto right_center = Eigen::Vector3d { pose.translation - y_axis * half_w };

        const auto left_id  = static_cast<std::size_t>(i) * 2;
        const auto right_id = left_id + 1;

        result[left_id] = Lightbar3d {
            .color = input.color,
            .upper = Point3d { Eigen::Vector3d { left_center + z_axis * half_h } },
            .lower = Point3d { Eigen::Vector3d { left_center - z_axis * half_h } },
        };
        result[right_id] = Lightbar3d {
            .color = input.color,
            .upper = Point3d { Eigen::Vector3d { right_center + z_axis * half_h } },
            .lower = Point3d { Eigen::Vector3d { right_center - z_axis * half_h } },
        };
    }
    return result;
}
