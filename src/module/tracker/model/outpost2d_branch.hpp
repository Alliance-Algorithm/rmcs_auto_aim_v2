#pragma once

#include "module/tracker/model/outpost2d.hpp"
#include "utility/math/outpost_layout.hpp"
#include "utility/math/pinhole.hpp"

namespace rmcs::outpost2d {

using StateVector = Eigen::Matrix<double, 5, 1>;
using Covariance  = Eigen::Matrix<double, 5, 5>;

inline constexpr int kX = 0;
inline constexpr int kY = 1;
inline constexpr int kZ = 2;
inline constexpr int kW = 3;
inline constexpr int kA = 4;

struct Mode {
    int direction = 0;
    int reference = 0;
};

inline constexpr auto kModes = std::array<Mode, 7> { {
    { +1, 0 },
    { +1, 1 },
    { +1, 2 },
    { -1, 0 },
    { -1, 1 },
    { -1, 2 },
    { 0, 1 },
} };

struct Frame {
    const util::PinholeCamera& camera;
    std::span<const Armor2d> armors;
    std::span<const Lightbar2d> bars;
    ArmorGenre genre = ArmorGenre::OUTPOST;
    ArmorColor color = ArmorColor::DARK;
};

struct Update {
    StateVector x = StateVector::Zero();
    Covariance P  = Covariance::Identity();
    int index     = 0;
    double yaw    = 0.0;
    double cost   = 0.0;
    std::vector<Outpost2dModel::Addition::Tracked> tracked;
};

struct Branch {
    StateVector x             = StateVector::Zero();
    Covariance P              = Covariance::Identity();
    Mode mode                 = { };
    int current_index         = 0;
    double last_yaw           = 0.0;
    double since_correct      = 0.0;
    std::size_t correct_count = 0;

    static auto create(const Eigen::Vector3d& center, double yaw, Mode branch_mode,
        const Outpost2dModel::Config& config) noexcept -> Branch;

    auto predict(double dt, const Outpost2dModel::Config& config) noexcept -> void;

    auto evaluate(const Frame& frame, const Outpost2dModel::Config& config) const
        -> std::optional<Update>;

    auto apply(const Update& update) noexcept -> void;

    auto to_state() const noexcept -> Outpost2dModel::State;
    auto layout(ArmorGenre genre, ArmorColor color) const noexcept -> OutpostLayout;
};

}
