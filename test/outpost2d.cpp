#include "module/tracker/model/outpost2d.hpp"

#include "utility/math/angle.hpp"
#include "utility/math/armor_visibility.hpp"
#include "utility/math/outpost_layout.hpp"
#include "utility/math/pinhole.hpp"
#include "utility/robot/constant.hpp"

#include <eigen3/Eigen/Geometry>
#include <gtest/gtest.h>
#include <random>

using namespace rmcs;

namespace {

auto make_rng(std::uint32_t seed) -> std::mt19937 { return std::mt19937 { seed }; }

struct SyntheticScene {
    Eigen::Vector3d center { 4.2, 0.35, 0.45 };
    int direction      = +1;
    int initial_plate  = 0;
    double initial_yaw = 0.0;

    std::array<double, 9> intrinsic {
        1722.23,
        0.0,
        701.31,
        0.0,
        1724.88,
        564.58,
        0.0,
        0.0,
        1.0,
    };
    std::array<double, 5> distortion { 0.0, 0.0, 0.0, 0.0, 0.0 };
    Transform camera_tf {
        .translation = Translation { Point3d { 0.0, 0.0, 0.35 } },
        .orientation = Orientation::kIdentity(),
    };

    auto true_layout(double t) const -> OutpostLayout {
        auto layout  = OutpostLayout { };
        layout.input = {
            .center = Translation { center },
            .yaw    = util::normalize_angle(initial_yaw + direction * kOutpostAngularSpeed * t),
            .reference_index = initial_plate,
            .genre           = ArmorGenre::OUTPOST,
            .color           = ArmorColor::BLUE,
        };
        return layout;
    }

    auto observe(double t, std::mt19937& rng, double noise_std_px = 1.2) const
        -> std::pair<Armor2ds, Lightbar2ds> {
        auto feature = CameraFeature { };
        feature.from(intrinsic);
        feature.from(distortion);
        feature.translation = camera_tf.translation;
        feature.orientation = camera_tf.orientation;
        const auto pinhole  = util::PinholeCamera::from(feature);

        auto noise  = std::normal_distribution<double> { 0.0, noise_std_px };
        auto jitter = [&](const Eigen::Vector2d& uv) {
            return cv::Point2f {
                static_cast<float>(uv.x() + (noise_std_px > 0.0 ? noise(rng) : 0.0)),
                static_cast<float>(uv.y() + (noise_std_px > 0.0 ? noise(rng) : 0.0)),
            };
        };

        const auto layout   = true_layout(t);
        const auto armors3d = layout.solve_armors();
        const auto bars3d   = layout.solve_lightbars();
        const auto full_max = util::deg2rad(70.0);
        const auto part_max = util::deg2rad(90.0);

        auto armors2d = Armor2ds { };
        auto bars2d   = Lightbar2ds { };

        for (int i = 0; i < 3; ++i) {
            const auto idx   = static_cast<std::size_t>(i);
            const auto left  = idx * 2;
            const auto right = left + 1;
            const auto vis =
                util::armor_visibility(armors3d[idx], pinhole.position, full_max, part_max);

            const auto tl = pinhole.project(bars3d[left].upper.make<Eigen::Vector3d>());
            const auto bl = pinhole.project(bars3d[left].lower.make<Eigen::Vector3d>());
            const auto tr = pinhole.project(bars3d[right].upper.make<Eigen::Vector3d>());
            const auto br = pinhole.project(bars3d[right].lower.make<Eigen::Vector3d>());

            if (vis.full() && tl && bl && tr && br) {
                auto a       = Armor2d { };
                a.genre      = ArmorGenre::OUTPOST;
                a.color      = ArmorColor::BLUE;
                a.shape      = ArmorShape::SMALL;
                a.confidence = 0.95;
                a.tl         = jitter(tl->uv);
                a.tr         = jitter(tr->uv);
                a.br         = jitter(br->uv);
                a.bl         = jitter(bl->uv);
                a.center     = (a.tl + a.tr + a.br + a.bl) * 0.25f;
                armors2d.push_back(a);
            } else if (vis.left && tl && bl) {
                const auto up = jitter(tl->uv);
                const auto lo = jitter(bl->uv);
                bars2d.push_back(Lightbar2d {
                    .genre = ArmorGenre::OUTPOST,
                    .color = ArmorColor::BLUE,
                    .upper = Point2d { up },
                    .lower = Point2d { lo },
                });
            } else if (vis.right && tr && br) {
                const auto up = jitter(tr->uv);
                const auto lo = jitter(br->uv);
                bars2d.push_back(Lightbar2d {
                    .genre = ArmorGenre::OUTPOST,
                    .color = ArmorColor::BLUE,
                    .upper = Point2d { up },
                    .lower = Point2d { lo },
                });
            }
        }
        return { armors2d, bars2d };
    }
};

} // namespace

TEST(outpost2d, uninitialized_state_is_safe_and_diverged) {
    const auto model = Outpost2dModel { Outpost2dModel::Config { } };
    EXPECT_FALSE(model.converge());
    EXPECT_TRUE(model.diverged());
    const auto state = model.state();
    EXPECT_TRUE(std::isnan(state.x));
    EXPECT_FALSE(model.current().has_value());
}

TEST(outpost2d, converges_across_all_rotating_modes_and_preserves_plate_order) {
    for (const auto direction : { +1, -1 }) {
        for (const auto initial_plate : { 0, 1, 2 }) {
            auto scene          = SyntheticScene { };
            scene.direction     = direction;
            scene.initial_plate = initial_plate;
            scene.initial_yaw   = std::numbers::pi + 0.12 * direction;

            auto rng =
                std::mt19937 { static_cast<std::uint32_t>(100 + direction * 10 + initial_plate) };
            auto model = Outpost2dModel { Outpost2dModel::Config { } };
            model.update_camera(scene.intrinsic, scene.distortion);
            model.update_transform(scene.camera_tf);

            const auto [init_armors, _] = scene.observe(0.0, rng, 1.0);
            ASSERT_FALSE(init_armors.empty());
            ASSERT_TRUE(model.init(init_armors));

            constexpr auto kDt    = 0.01;
            constexpr auto kSteps = 180;
            for (int step = 1; step <= kSteps; ++step) {
                const auto t              = step * kDt;
                const auto [armors, bars] = scene.observe(t, rng, 1.0);
                model.predict(kDt);
                if (!armors.empty()) model.correct(armors, bars);
                ASSERT_FALSE(model.diverged())
                    << "Diverged at step " << step << " dir=" << direction
                    << " plate=" << initial_plate;
            }

            EXPECT_TRUE(model.converge())
                << "Did not converge for dir=" << direction << " plate=" << initial_plate;

            const auto state = model.state();
            EXPECT_EQ(static_cast<int>(state.index), initial_plate);
            EXPECT_NEAR(state.rotation_speed, direction * kOutpostAngularSpeed, 0.2);

            const auto pred_aim = state.get_aimpoints();
            const auto true_aim = scene.true_layout(kSteps * kDt).solve_armors();
            ASSERT_EQ(pred_aim.size(), 3U);
            for (std::size_t i = 0; i < 3; ++i) {
                const auto err = (pred_aim[i].make<Eigen::Vector3d>()
                    - true_aim[i].translation.make<Eigen::Vector3d>())
                                     .norm();
                EXPECT_LT(err, 0.035) << "Plate " << i << " error too large for dir=" << direction
                                      << " plate=" << initial_plate;
            }
        }
    }
}

TEST(outpost2d, converges_on_static_outpost_and_recovers_after_short_frame_drop) {
    // 1. 静止前哨站
    {
        auto scene          = SyntheticScene { };
        scene.direction     = 0;
        scene.initial_plate = 1;
        scene.initial_yaw   = std::numbers::pi - 0.15;

        auto rng   = make_rng(42U);
        auto model = Outpost2dModel { Outpost2dModel::Config { } };
        model.update_camera(scene.intrinsic, scene.distortion);
        model.update_transform(scene.camera_tf);

        const auto [init_armors, _] = scene.observe(0.0, rng, 0.8);
        ASSERT_TRUE(model.init(init_armors));

        for (int step = 1; step <= 120; ++step) {
            const auto [armors, bars] = scene.observe(step * 0.01, rng, 0.8);
            model.predict(0.01);
            model.correct(armors, bars);
        }
        EXPECT_TRUE(model.converge());
        EXPECT_NEAR(model.state().rotation_speed, 0.0, 1e-9);
    }

    // 2. 0.25s 丢帧恢复 + 误检抗干扰 + 超时发散
    {
        auto scene          = SyntheticScene { };
        scene.direction     = +1;
        scene.initial_plate = 0;
        scene.initial_yaw   = std::numbers::pi;

        auto cfg                 = Outpost2dModel::Config { };
        cfg.converge_unique_mode = false;
        auto rng                 = make_rng(77U);
        auto model               = Outpost2dModel { cfg };
        model.update_camera(scene.intrinsic, scene.distortion);
        model.update_transform(scene.camera_tf);

        const auto [init_armors, _] = scene.observe(0.0, rng, 1.0);
        ASSERT_TRUE(model.init(init_armors));

        for (int step = 1; step <= 160; ++step) {
            const auto t = step * 0.01;
            model.predict(0.01);
            // 在 0.70s ~ 0.95s 模拟持续 0.25s 失帧
            if (step >= 70 && step < 95) continue;

            auto [armors, bars] = scene.observe(t, rng, 1.0);
            // 注入离群误检装甲板与杂波灯条
            if (step % 5 == 0) {
                auto clutter  = Armor2d { };
                clutter.genre = ArmorGenre::OUTPOST;
                clutter.color = ArmorColor::BLUE;
                clutter.tl    = { 120.0f, 120.0f };
                clutter.tr    = { 165.0f, 120.0f };
                clutter.br    = { 165.0f, 145.0f };
                clutter.bl    = { 120.0f, 145.0f };
                armors.push_back(clutter);

                bars.push_back(Lightbar2d {
                    .genre = ArmorGenre::OUTPOST,
                    .color = ArmorColor::BLUE,
                    .upper = Point2d { 1100.0, 200.0 },
                    .lower = Point2d { 1100.0, 230.0 },
                });
            }
            if (!armors.empty()) model.correct(armors, bars);
            ASSERT_FALSE(model.diverged())
                << "Diverged during dropout/clutter test at step " << step;
        }
        EXPECT_TRUE(model.converge());

        // 停止观测超过 timeout_correct (0.5s) 后应判定发散
        model.predict(0.6);
        EXPECT_TRUE(model.diverged());
    }
}
