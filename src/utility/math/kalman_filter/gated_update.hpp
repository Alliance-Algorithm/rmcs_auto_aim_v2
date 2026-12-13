#pragma once

#include <cmath>
#include <eigen3/Eigen/Cholesky>
#include <numbers>
#include <optional>

namespace rmcs::util {

template <int N>
struct GatedResult {
    Eigen::Matrix<double, N, 1> state;
    Eigen::Matrix<double, N, N> covariance;
    double mahalanobis = 0.0;
    double nll         = 0.0;
};

template <int N, int M>
auto gated_update(const Eigen::Matrix<double, N, 1>& x, const Eigen::Matrix<double, N, N>& P,
    const Eigen::Matrix<double, M, 1>& innovation, const Eigen::Matrix<double, M, N>& H,
    const Eigen::Matrix<double, M, M>& R, double gate_chi2) -> std::optional<GatedResult<N>> {
    using StateVec   = Eigen::Matrix<double, N, 1>;
    using StateMat   = Eigen::Matrix<double, N, N>;
    using ObsMat     = Eigen::Matrix<double, M, M>;
    using KalmanGain = Eigen::Matrix<double, N, M>;

    const auto obs_dim = innovation.rows();
    if (obs_dim == 0 || !innovation.allFinite() || !H.allFinite() || !R.allFinite()) {
        return std::nullopt;
    }

    const auto S    = ObsMat { H * P * H.transpose() + R };
    const auto ldlt = S.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return std::nullopt;
    if (!(ldlt.vectorD().array() > 1e-12).all()) return std::nullopt;

    const auto mahalanobis = innovation.dot(ldlt.solve(innovation));
    if (!std::isfinite(mahalanobis) || mahalanobis < 0.0 || mahalanobis > gate_chi2) {
        return std::nullopt;
    }

    const auto gain  = KalmanGain { ldlt.solve((P * H.transpose()).transpose()).transpose() };
    const auto state = StateVec { x + gain * innovation };
    if (!state.allFinite()) return std::nullopt;

    const auto complement = StateMat { StateMat::Identity() - gain * H };
    auto covariance       = StateMat {
        complement * P * complement.transpose() + gain * R * gain.transpose(),
    };
    covariance = (0.5 * (covariance + covariance.transpose())).eval();
    if (!covariance.allFinite()) return std::nullopt;

    const auto log_det = ldlt.vectorD().array().log().sum();
    const auto nll     = 0.5
        * (mahalanobis + log_det + static_cast<double>(obs_dim) * std::log(2.0 * std::numbers::pi));
    if (!std::isfinite(nll)) return std::nullopt;

    return GatedResult<N> {
        .state       = state,
        .covariance  = covariance,
        .mahalanobis = mahalanobis,
        .nll         = nll,
    };
}

}
