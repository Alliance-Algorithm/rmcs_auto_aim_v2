#include "utility/math/pinhole.hpp"
#include "utility/math/armor_visibility.hpp"
#include "utility/math/conversion.hpp"
#include "utility/math/kalman_filter/gated_update.hpp"
#include "utility/math/outpost_layout.hpp"
#include "utility/math/reprojection.hpp"

#include <eigen3/Eigen/Geometry>
#include <gtest/gtest.h>

using namespace rmcs;

TEST(pinhole, matches_opencv_zero_distortion_and_numeric_jacobian) {
    auto feature = CameraFeature { };
    feature.from(std::array<double, 9> {
        1722.23,
        0.0,
        701.31,
        0.0,
        1724.88,
        564.58,
        0.0,
        0.0,
        1.0,
    });
    feature.from(std::array<double, 5> { 0.0, 0.0, 0.0, 0.0, 0.0 });
    feature.translation = Translation { Point3d { 0.15, -0.08, 0.42 } };
    const auto q_cam    = Eigen::Quaterniond {
        Eigen::AngleAxisd { 0.23, Eigen::Vector3d::UnitZ() }
            * Eigen::AngleAxisd { -0.11, Eigen::Vector3d::UnitY() }
            * Eigen::AngleAxisd { 0.05, Eigen::Vector3d::UnitX() },
    };
    feature.orientation = Orientation { q_cam };

    const auto pinhole = util::PinholeCamera::from(feature);
    const auto points  = std::array<Eigen::Vector3d, 3> {
        Eigen::Vector3d { 4.2, 0.7, 0.6 },
        Eigen::Vector3d { 2.8, -0.4, 0.1 },
        Eigen::Vector3d { 6.1, 1.3, -0.3 },
    };

    for (const auto& pt : points) {
        const auto proj = pinhole.project(pt);
        ASSERT_TRUE(proj.has_value());

        const auto p_cam_ros = Eigen::Vector3d { q_cam.conjugate() * (pt - pinhole.position) };
        const auto p_cam_ocv = util::ros2opencv_position(p_cam_ros);
        const auto cv_proj   = util::reproject_point(Point3d { p_cam_ocv }, feature);
        ASSERT_TRUE(cv_proj.has_value());

        // reproject_point 内部使用 float Point3f，精度约 1e-3 px
        EXPECT_NEAR(proj->uv.x(), cv_proj->x, 2e-3);
        EXPECT_NEAR(proj->uv.y(), cv_proj->y, 2e-3);

        constexpr auto kEps = 1.0e-6;
        for (int axis = 0; axis < 3; ++axis) {
            auto delta    = Eigen::Vector3d::Zero().eval();
            delta[axis]   = kEps;
            const auto p1 = pinhole.project(pt + delta);
            const auto p0 = pinhole.project(pt - delta);
            ASSERT_TRUE(p1 && p0);

            const auto num_col = Eigen::Vector2d { (p1->uv - p0->uv) / (2.0 * kEps) };
            EXPECT_NEAR(proj->jacobian(0, axis), num_col.x(), 1e-5);
            EXPECT_NEAR(proj->jacobian(1, axis), num_col.y(), 1e-5);
        }
    }

    // 位于相机后方的点应返回 nullopt
    EXPECT_FALSE(pinhole.project(Eigen::Vector3d { -2.0, 0.0, 0.0 }).has_value());
}

TEST(pinhole, undistort_recovers_pinhole_pixels) {
    auto feature = CameraFeature { };
    feature.from(std::array<double, 9> {
        1722.23,
        0.0,
        701.31,
        0.0,
        1724.88,
        564.58,
        0.0,
        0.0,
        1.0,
    });
    feature.from(std::array<double, 5> { -0.064232, -0.087667, 0.0, 0.0, 0.792382 });

    const auto pinhole  = util::PinholeCamera::from(feature);
    const auto pt_odom  = Eigen::Vector3d { 4.0, 0.9, 0.5 };
    const auto expected = pinhole.project(pt_odom);
    ASSERT_TRUE(expected.has_value());

    const auto distorted =
        util::reproject_point(Point3d { util::ros2opencv_position(pt_odom) }, feature);
    ASSERT_TRUE(distorted.has_value());

    auto pixels = std::array<cv::Point2f, 1> { distorted->make<cv::Point2f>() };
    util::undistort_points(feature, pixels);
    EXPECT_NEAR(pixels[0].x, expected->uv.x(), 5e-2);
    EXPECT_NEAR(pixels[0].y, expected->uv.y(), 5e-2);
}

TEST(pinhole, armor_visibility_selects_near_lightbar_at_steep_angles) {
    const auto cam_pos  = Eigen::Vector3d { 4.5, 0.0, 0.0 };
    const auto full_max = util::deg2rad(70.0);
    const auto part_max = util::deg2rad(90.0);

    for (const auto yaw_deg : { +78.0, -78.0 }) {
        auto layout  = OutpostLayout { };
        layout.input = {
            .center          = Translation { Point3d { 0.0, 0.0, 0.0 } },
            .yaw             = util::deg2rad(yaw_deg),
            .reference_index = 0,
        };
        const auto armors = layout.solve_armors();
        const auto bars   = layout.solve_lightbars();
        const auto vis    = util::armor_visibility(armors[0], cam_pos, full_max, part_max);

        EXPECT_TRUE(vis.any());
        EXPECT_FALSE(vis.full());

        const auto dist_left  = (bars[0].upper.make<Eigen::Vector3d>() - cam_pos).norm();
        const auto dist_right = (bars[1].upper.make<Eigen::Vector3d>() - cam_pos).norm();
        if (dist_left < dist_right) {
            EXPECT_TRUE(vis.left);
            EXPECT_FALSE(vis.right);
        } else {
            EXPECT_FALSE(vis.left);
            EXPECT_TRUE(vis.right);
        }
    }
}

TEST(pinhole, gated_update_matches_closed_form_and_enforces_gate) {
    const auto x0 = Eigen::Vector2d { 1.0, -2.0 };
    const auto P0 = Eigen::Matrix2d { (Eigen::Matrix2d { } << 4.0, 0.0, 0.0, 1.0).finished() };
    const auto H  = Eigen::Matrix2d::Identity().eval();
    const auto R  = Eigen::Matrix2d::Identity().eval();
    const auto y  = Eigen::Vector2d { 1.0, 1.0 };

    const auto ok = util::gated_update<2, 2>(x0, P0, y, H, R, 10.0);
    ASSERT_TRUE(ok.has_value());
    EXPECT_NEAR(ok->state[0], 1.0 + 4.0 / 5.0, 1e-12);
    EXPECT_NEAR(ok->state[1], -2.0 + 1.0 / 2.0, 1e-12);
    EXPECT_NEAR(ok->covariance(0, 0), 4.0 / 5.0, 1e-12);
    EXPECT_NEAR(ok->covariance(1, 1), 1.0 / 2.0, 1e-12);
    EXPECT_NEAR(ok->mahalanobis, 1.0 / 5.0 + 1.0 / 2.0, 1e-12);

    const auto rejected =
        util::gated_update<2, 2>(x0, P0, Eigen::Vector2d { 10.0, 10.0 }, H, R, 5.0);
    EXPECT_FALSE(rejected.has_value());
}
