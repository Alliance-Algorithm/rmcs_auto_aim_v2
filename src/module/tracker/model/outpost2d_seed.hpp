#pragma once

#include "module/tracker/model/outpost2d.hpp"
#include "utility/math/pinhole.hpp"

namespace rmcs::outpost2d {

struct Seed {
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    double yaw             = 0.0;
    double rmse            = 0.0;
    Armor2d armor { };
};

auto make_seed(const CameraFeature& camera_feature, const util::PinholeCamera& pinhole,
    std::span<const Armor2d> armors, const Outpost2dModel::Config& config) -> std::optional<Seed>;

}
