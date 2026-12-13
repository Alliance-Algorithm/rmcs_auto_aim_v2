#include "utility/math/outpost_layout.hpp"

#include "utility/math/angle.hpp"
#include "utility/math/pinhole.hpp"
#include "utility/robot/constant.hpp"

#include <eigen3/Eigen/Geometry>
#include <gtest/gtest.h>

using namespace rmcs;

TEST(outpost_layout, matches_analytic_geometry_and_height_order) {
    constexpr auto kAngleStep = 2.0 * std::numbers::pi / 3.0;
    const auto center         = Eigen::Vector3d { 4.2, -0.8, 0.55 };
    const auto yaw            = 0.35;

    for (const auto ref : { 0, 1, 2 }) {
        auto layout  = OutpostLayout { };
        layout.input = {
            .center          = Translation { center },
            .yaw             = yaw,
            .reference_index = ref,
            .genre           = ArmorGenre::OUTPOST,
            .color           = ArmorColor::BLUE,
        };

        const auto armors = layout.solve_armors();
        EXPECT_GT(armors[0].translation.z, armors[1].translation.z);
        EXPECT_GT(armors[1].translation.z, armors[2].translation.z);
        EXPECT_NEAR(
            armors[0].translation.z - armors[1].translation.z, kOutpostArmorHeightStep, 1e-12);
        EXPECT_NEAR(
            armors[1].translation.z - armors[2].translation.z, kOutpostArmorHeightStep, 1e-12);

        for (int i = 0; i < 3; ++i) {
            const auto offset = i - ref;
            const auto angle  = yaw + offset * kAngleStep;
            const auto& pos   = armors[static_cast<std::size_t>(i)].translation;
            EXPECT_NEAR(pos.x, center.x() + kOutpostRadius * std::cos(angle), 1e-12);
            EXPECT_NEAR(pos.y, center.y() + kOutpostRadius * std::sin(angle), 1e-12);
            EXPECT_NEAR(pos.z, center.z() - offset * kOutpostArmorHeightStep, 1e-12);

            const auto recovered =
                OutpostLayout::from_armor(armors[static_cast<std::size_t>(i)], i);
            EXPECT_NEAR(recovered.center.x, pos.x - kOutpostRadius * std::cos(angle), 1e-12);
            EXPECT_NEAR(recovered.center.y, pos.y - kOutpostRadius * std::sin(angle), 1e-12);
            EXPECT_NEAR(util::normalize_angle(recovered.yaw - angle), 0.0, 1e-12);
        }

        const auto round_trip =
            OutpostLayout::from_armor(armors[static_cast<std::size_t>(ref)], ref);
        EXPECT_NEAR(round_trip.center.x, center.x(), 1e-12);
        EXPECT_NEAR(round_trip.center.y, center.y(), 1e-12);
        EXPECT_NEAR(round_trip.center.z, center.z(), 1e-12);
        EXPECT_NEAR(util::normalize_angle(round_trip.yaw - yaw), 0.0, 1e-12);
    }
}

TEST(outpost_layout, lightbar_left_right_and_upper_lower_conventions) {
    // 前哨站在原点，0 号板朝向 +X，相机在 (+4, 0, 0) 朝向 -X 观察
    auto layout  = OutpostLayout { };
    layout.input = {
        .center          = Translation { Point3d { 0.0, 0.0, 0.0 } },
        .yaw             = 0.0,
        .reference_index = 0,
    };
    const auto bars = layout.solve_lightbars();

    auto camera = CameraFeature { };
    camera.from(std::array<double, 9> { 1700.0, 0.0, 720.0, 0.0, 1700.0, 540.0, 0.0, 0.0, 1.0 });
    camera.from(std::array<double, 5> { 0.0, 0.0, 0.0, 0.0, 0.0 });
    camera.translation = Translation { Point3d { 4.0, 0.0, 0.0 } };
    camera.orientation = Orientation {
        Eigen::Quaterniond { Eigen::AngleAxisd { std::numbers::pi, Eigen::Vector3d::UnitZ() } },
    };

    const auto pinhole = util::PinholeCamera::from(camera);
    const auto tl      = pinhole.project(bars[0].upper.make<Eigen::Vector3d>());
    const auto bl      = pinhole.project(bars[0].lower.make<Eigen::Vector3d>());
    const auto tr      = pinhole.project(bars[1].upper.make<Eigen::Vector3d>());
    const auto br      = pinhole.project(bars[1].lower.make<Eigen::Vector3d>());

    ASSERT_TRUE(tl && bl && tr && br);
    EXPECT_LT(tl->uv.x(), tr->uv.x());
    EXPECT_LT(bl->uv.x(), br->uv.x());
    EXPECT_LT(tl->uv.y(), bl->uv.y());
    EXPECT_LT(tr->uv.y(), br->uv.y());
}
