#include "pinhole.hpp"

#include <eigen3/Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <vector>

namespace rmcs::util {

auto PinholeCamera::from(const CameraFeature& feature) noexcept -> PinholeCamera {
    return PinholeCamera {
        .fx = feature.camera_matrix[0][0],
        .fy = feature.camera_matrix[1][1],
        .cx = feature.camera_matrix[0][2],
        .cy = feature.camera_matrix[1][2],
        .r_cam_from_odom =
            feature.orientation.make<Eigen::Quaterniond>().conjugate().toRotationMatrix(),
        .position = feature.translation.make<Eigen::Vector3d>(),
    };
}

auto PinholeCamera::project(const Eigen::Vector3d& point_odom, double min_depth) const noexcept
    -> std::optional<Projection> {
    const auto p_cam = Eigen::Vector3d { r_cam_from_odom * (point_odom - position) };
    const auto xc    = p_cam.x();
    if (!std::isfinite(xc) || xc < min_depth) return std::nullopt;

    const auto yc     = p_cam.y();
    const auto zc     = p_cam.z();
    const auto inv_x  = 1.0 / xc;
    const auto inv_x2 = inv_x * inv_x;

    const auto uv = Eigen::Vector2d {
        cx - fx * yc * inv_x,
        cy - fy * zc * inv_x,
    };
    if (!uv.allFinite()) return std::nullopt;

    auto j_cam = Eigen::Matrix<double, 2, 3> { };
    j_cam << fx * yc * inv_x2, -fx * inv_x, 0.0, //
        fy * zc * inv_x2, 0.0, -fy * inv_x;

    return Projection {
        .uv       = uv,
        .jacobian = (j_cam * r_cam_from_odom).eval(),
    };
}

auto undistort_points(const CameraFeature& feature, std::span<cv::Point2f> points) -> void {
    if (points.empty()) return;

    const auto intrinsic = feature.intrinsic();
    const auto input     = std::vector<cv::Point2f> { points.begin(), points.end() };
    auto output          = std::vector<cv::Point2f> { };
    cv::undistortPoints(input, output, intrinsic, feature.distortion(), cv::noArray(), intrinsic);
    if (output.size() == points.size()) {
        std::ranges::copy(output, points.begin());
    }
}

}
