#pragma once

#include "utility/pimpl.hpp"
#include "utility/robot/armor.hpp"

#include <cstdint>
#include <span>

namespace rmcs {

class Outpost2dModel {
    RMCS_PIMPL_DEFINITION(Outpost2dModel)

public:
    struct State {
        // 前哨站旋转中心在世界坐标系下的位置（z 为参考板高度）
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;

        // 以参考装甲板朝向为基准的角速度与 yaw 角
        double rotation_speed = 0.0;
        double rotation_angle = 0.0;

        std::uint8_t index = 0;

        auto transition(double seconds) -> void;

        auto get_direction() const -> Point3d;
        auto get_aimpoints() const -> std::vector<Point3d>;
        auto get_rotation_speed() const -> double;
    };

    struct Config {
        // 过程噪声 (Q)
        double noise_xy    = 1.0e-5;
        double noise_z     = 1.0e-5;
        double noise_speed = 1.0e-3;
        double noise_angle = 1.0e-3;

        // 观测噪声（像素标准差，R = noise_pixel^2 * I）
        double noise_pixel = 5.0;

        // 可见性角度阈值（度）
        double view_full_max = 75.0;
        double view_part_max = 90.0;

        // 门禁
        double gate_chi2_per_dim    = 7.5;
        double center_jump_near     = 0.25;
        double center_jump_far      = 0.40;
        double center_jump_range    = 5.0;
        double plate_switch_yaw_min = 50.0;
        double speed_ratio_min      = 0.70;
        double speed_ratio_max      = 1.30;
        double bar_gate_px          = 6.0;

        // 代价与多假设打分
        double cost_miss    = 2.0;
        double cost_clutter = 22.0;
        double cost_cap     = 8.0;
        double score_decay  = 0.98;

        // 剪枝
        double prune_score             = 20.0;
        std::int64_t prune_frames      = 3;
        std::int64_t prune_min_updates = 12;
        double prune_min_elapsed       = 0.25;

        // 收敛与发散
        bool converge_unique_mode         = true;
        std::int64_t converge_min_updates = 10;
        double converge_min_elapsed       = 0.2;
        double converge_max_cov_xy        = 0.01;
        double converge_max_cov_angle     = 0.01;
        double timeout_correct            = 0.5;

        // 初始化
        double init_max_error_px   = 5.0;
        std::int64_t init_gn_iters = 10;
        double init_gn_damping     = 1.0e-3;

        // 初始协方差对角线
        double init_cov_xy    = 1.0;
        double init_cov_z     = 0.04;
        double init_cov_speed = 0.04;
        double init_cov_angle = 0.4;
    };

    struct Addition {
        struct Tracked {
            int lightbar_id;
            Point2d point;
        };
        std::vector<Tracked> tracked;
        std::array<Armor2d, 3> armors;
    };

    explicit Outpost2dModel(const Config&) noexcept;

    auto update_camera(std::array<double, 9>, std::array<double, 5>) noexcept -> void;
    auto update_transform(const Transform&) noexcept -> void;

    auto init(std::span<const Armor2d> armors) noexcept -> bool;
    auto predict(double dt) noexcept -> void;
    auto correct(std::span<const Armor2d> armors, std::span<const Lightbar2d> lightbars) noexcept
        -> void;

    auto state() const noexcept -> State;
    auto full() const -> std::array<Armor3d, 3>;
    auto current() const -> std::optional<Armor3d>;
    auto addition() const -> const Addition&;

    auto converge() const -> bool;
    auto diverged() const -> bool;
};

}
