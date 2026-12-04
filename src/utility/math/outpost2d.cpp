#include "outpost2d.hpp"
#include "utility/robot/constant.hpp"

#include <eigen3/Eigen/Geometry>

using namespace rmcs;

namespace details {

struct ArmorPose {
    Eigen::Vector3d translation;
    Eigen::Quaterniond orientation;
};

auto compute_armor_poses(const Outpost2dSolution::Input& input) {
    const auto q = input.toward.make<Eigen::Quaterniond>();
    const auto c = input.center.make<Eigen::Vector3d>();
    const double abs_ref_index = static_cast<double>(input.abs_ref_index);

    constexpr auto kRadius     = kOutpostRadius;
    constexpr auto kPitch      = kPredictedOutpostArmorPitch;
    constexpr auto kHeightStep = kOutpostArmorHeightStep;
    constexpr auto kAngleStep  = 2.0 * std::numbers::pi / 3.0;

    const auto O02a_dir = Eigen::Vector3d { q * Eigen::AngleAxisd { ((- abs_ref_index) * kAngleStep), Eigen::Vector3d::UnitZ() } *Eigen::Vector3d::UnitX() };
    const auto O12a_dir = Eigen::Vector3d { q * Eigen::AngleAxisd { ((1 - abs_ref_index) * kAngleStep), Eigen::Vector3d::UnitZ() } *Eigen::Vector3d::UnitX() };
    const auto O22a_dir = Eigen::Vector3d { q * Eigen::AngleAxisd { ((2 - abs_ref_index) * kAngleStep), Eigen::Vector3d::UnitZ() } *Eigen::Vector3d::UnitX() };

    auto make_orientation = [&q,kPitch](double delta) {
        return Eigen::Quaterniond {
            Eigen::AngleAxisd { delta, Eigen::Vector3d::UnitZ() } * q
                * Eigen::AngleAxisd { kPitch, Eigen::Vector3d::UnitY() },
        };
    };

    const auto vz = Eigen::Vector3d::UnitZ();

    //  前哨站按id照下面的顺序排列,顺时针转动下会从0-1-2-0（正方向是逆时针）
    // [ UPPER--0 ]
    //             [ MIDDLE--1 ]
    //                         [ LOWER--2 ]
    // delta = armor→center 方向相对 toward X 轴的 Z 轴旋转量

    return std::array {
        ArmorPose { c + kRadius * O02a_dir + vz * (abs_ref_index * kHeightStep), make_orientation((- abs_ref_index+3.0 / 2.0)  * kAngleStep) },
        ArmorPose { c + kRadius * O12a_dir + vz * ((abs_ref_index - 1) * kHeightStep), make_orientation((1 - abs_ref_index + 3.0 / 2.0) * kAngleStep) },
        ArmorPose { c + kRadius * O22a_dir + vz * ((abs_ref_index - 2) * kHeightStep), make_orientation((2 - abs_ref_index + 3.0 / 2.0) * kAngleStep) },
    };

}

} // namespace

auto Outpost2dSolution::solve_armors() -> std::array<Armor3d, 3> {
    const auto poses = details::compute_armor_poses(input);

    auto make_armor = [&](int id, const details::ArmorPose& pose) {
        return Armor3d {
            .genre       = input.genre,
            .color       = input.color,
            .id          = id,
            .translation = Translation { pose.translation },
            .orientation = Orientation { pose.orientation },
        };
    };

    return {
        make_armor(0, poses[0]),
        make_armor(1, poses[1]),
        make_armor(2, poses[2]),
    };
}

auto Outpost2dSolution::solve_lightbars() -> std::array<Lightbar3d, 6> {
    const auto poses = details::compute_armor_poses(input);

    const auto is_large = DeviceIds::kLargeArmor().contains(input.genre);
    const auto half_w   = (is_large ? kLargeArmorWidth : kSmallArmorWidth) * 0.5;
    const auto half_h   = kLightBarHeight * 0.5;

    auto result = std::array<Lightbar3d, 6> { };

    for (const auto i : std::views::iota(0, 3)) {
        const auto y_axis = Eigen::Vector3d { poses[i].orientation * Eigen::Vector3d::UnitY() };
        const auto z_axis = Eigen::Vector3d { poses[i].orientation * Eigen::Vector3d::UnitZ() };

        // 上、中、下三块板的灯条索引依次为 0/1、2/3、4/5。
        // 每块板的 2*i 对应板局部 +Y 侧，2*i+1 对应板局部 -Y 侧。
        const auto center = Eigen::Vector3d { poses[i].translation };
        const auto ev_pt  = Eigen::Vector3d { center + y_axis * half_w };
        const auto od_pt  = Eigen::Vector3d { center - y_axis * half_w };

        const auto ev_up = Eigen::Vector3d { ev_pt + z_axis * half_h };
        const auto ev_lo = Eigen::Vector3d { ev_pt - z_axis * half_h };
        const auto od_up = Eigen::Vector3d { od_pt + z_axis * half_h };
        const auto od_lo = Eigen::Vector3d { od_pt - z_axis * half_h };

        result[i * 2 + 0] = Lightbar3d {
            .color = input.color,
            .upper = Point3d { ev_up.x(), ev_up.y(), ev_up.z() },
            .lower = Point3d { ev_lo.x(), ev_lo.y(), ev_lo.z() },
        };
        result[i * 2 + 1] = Lightbar3d {
            .color = input.color,
            .upper = Point3d { od_up.x(), od_up.y(), od_up.z() },
            .lower = Point3d { od_lo.x(), od_lo.y(), od_lo.z() },
        };
    }
    return result;
}
