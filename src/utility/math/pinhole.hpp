#pragma once

#include "utility/math/camera.hpp"

#include <eigen3/Eigen/Core>
#include <opencv2/core/types.hpp>
#include <optional>
#include <span>

namespace rmcs::util {

struct PinholeCamera {
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;

    Eigen::Matrix3d r_cam_from_odom = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position        = Eigen::Vector3d::Zero();

    static auto from(const CameraFeature& feature) noexcept -> PinholeCamera;

    struct Projection {
        Eigen::Vector2d uv;
        Eigen::Matrix<double, 2, 3> jacobian;
    };

    auto project(const Eigen::Vector3d& point_odom, double min_depth = 0.1) const noexcept
        -> std::optional<Projection>;
};

auto undistort_points(const CameraFeature& feature, std::span<cv::Point2f> points) -> void;

}
