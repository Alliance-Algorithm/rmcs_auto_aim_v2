#include "outpost2d_branch.hpp"

#include "utility/math/angle.hpp"
#include "utility/math/armor_visibility.hpp"
#include "utility/math/hungarian.hpp"
#include "utility/math/kalman_filter/gated_update.hpp"
#include "utility/robot/constant.hpp"

namespace rmcs::outpost2d {

namespace {

    constexpr int kPlateCount = OutpostLayout::kPlateCount;
    constexpr int kBarCount   = OutpostLayout::kBarCount;
    constexpr auto kAngleStep = 2.0 * std::numbers::pi / kPlateCount;

    using PlateVector   = Eigen::Matrix<double, 8, 1>;
    using PlateJacobian = Eigen::Matrix<double, 8, 5>;
    using PlateNoise    = Eigen::Matrix<double, 8, 8>;
    using BarVector     = Eigen::Vector4d;
    using BarJacobian   = Eigen::Matrix<double, 4, 5>;

    struct LayoutProjection {
        std::array<BarVector, kBarCount> bar_uv { };
        std::array<BarJacobian, kBarCount> bar_jacobian { };
        std::array<bool, kBarCount> bar_visible { };
        std::array<bool, kPlateCount> plate_visible { };

        auto plate_observation(int plate_index) const noexcept -> PlateVector {
            const auto left  = static_cast<std::size_t>(plate_index) * 2;
            const auto right = left + 1;

            auto obs = PlateVector { };
            obs << bar_uv[left].head<2>(), bar_uv[right].head<2>(), bar_uv[right].tail<2>(),
                bar_uv[left].tail<2>();
            return obs;
        }

        auto plate_jacobian(int plate_index) const noexcept -> PlateJacobian {
            const auto left  = static_cast<std::size_t>(plate_index) * 2;
            const auto right = left + 1;

            auto jacobian              = PlateJacobian { };
            jacobian.block<2, 5>(0, 0) = bar_jacobian[left].topRows<2>();
            jacobian.block<2, 5>(2, 0) = bar_jacobian[right].topRows<2>();
            jacobian.block<2, 5>(4, 0) = bar_jacobian[right].bottomRows<2>();
            jacobian.block<2, 5>(6, 0) = bar_jacobian[left].bottomRows<2>();
            return jacobian;
        }
    };

    auto project_point_state(const util::PinholeCamera& camera, const Eigen::Vector3d& center,
        const Eigen::Vector3d& point_odom)
        -> std::optional<std::pair<Eigen::Vector2d, Eigen::Matrix<double, 2, 5>>> {
        const auto proj = camera.project(point_odom);
        if (!proj) return std::nullopt;

        auto jacobian               = Eigen::Matrix<double, 2, 5>::Zero().eval();
        jacobian.block<2, 3>(0, kX) = proj->jacobian;
        const auto dp_dtheta        = Eigen::Vector3d {
            -(point_odom.y() - center.y()),
            point_odom.x() - center.x(),
            0.0,
        };
        jacobian.col(kA) = proj->jacobian * dp_dtheta;
        return std::pair { proj->uv, jacobian };
    }

    auto project_layout(const util::PinholeCamera& camera, const StateVector& state,
        int reference_index, ArmorGenre genre, ArmorColor color,
        const Outpost2dModel::Config& config) -> LayoutProjection {
        const auto center = Eigen::Vector3d { state[kX], state[kY], state[kZ] };
        auto layout       = OutpostLayout { };
        layout.input      = {
            .center          = Translation { center },
            .yaw             = state[kA],
            .reference_index = reference_index,
            .genre           = genre,
            .color           = color,
        };

        const auto armors = layout.solve_armors();
        const auto bars   = layout.solve_lightbars();

        auto out          = LayoutProjection { };
        auto projected_ok = std::array<bool, kBarCount> { };

        for (int b = 0; b < kBarCount; ++b) {
            const auto idx = static_cast<std::size_t>(b);
            const auto upper =
                project_point_state(camera, center, bars[idx].upper.make<Eigen::Vector3d>());
            const auto lower =
                project_point_state(camera, center, bars[idx].lower.make<Eigen::Vector3d>());
            if (!upper || !lower) continue;

            out.bar_uv[idx].head<2>()             = upper->first;
            out.bar_uv[idx].tail<2>()             = lower->first;
            out.bar_jacobian[idx].topRows<2>()    = upper->second;
            out.bar_jacobian[idx].bottomRows<2>() = lower->second;
            projected_ok[idx]                     = true;
        }

        const auto full_max = util::deg2rad(config.view_full_max);
        const auto part_max = util::deg2rad(config.view_part_max);

        for (int i = 0; i < kPlateCount; ++i) {
            const auto plate_idx = static_cast<std::size_t>(i);
            const auto left_idx  = plate_idx * 2;
            const auto right_idx = left_idx + 1;

            const auto vis =
                util::armor_visibility(armors[plate_idx], camera.position, full_max, part_max);
            out.bar_visible[left_idx]  = vis.left && projected_ok[left_idx];
            out.bar_visible[right_idx] = vis.right && projected_ok[right_idx];
            out.plate_visible[plate_idx] =
                vis.full() && projected_ok[left_idx] && projected_ok[right_idx];
        }
        return out;
    }

    auto armor_observation(const Armor2d& armor) noexcept -> PlateVector {
        auto obs = PlateVector { };
        obs << armor.tl.x, armor.tl.y, armor.tr.x, armor.tr.y, armor.br.x, armor.br.y, armor.bl.x,
            armor.bl.y;
        return obs;
    }

    auto armor_pixel_height(const PlateVector& points) noexcept -> double {
        return 0.5
            * ((points.segment<2>(0) - points.segment<2>(6)).norm()
                + (points.segment<2>(2) - points.segment<2>(4)).norm());
    }

    auto check_speed_and_phase(const StateVector& prior, StateVector& candidate, Mode mode,
        const Outpost2dModel::Config& config) noexcept -> bool {
        candidate[kA] = util::normalize_angle(candidate[kA]);
        if (std::abs(util::normalize_angle(candidate[kA] - prior[kA])) > 0.5 * kAngleStep) {
            return false;
        }
        if (mode.direction == 0) {
            candidate[kW] = 0.0;
            return true;
        }
        const auto signed_speed = mode.direction * candidate[kW];
        const auto min_speed    = config.speed_ratio_min * kOutpostAngularSpeed;
        const auto max_speed    = config.speed_ratio_max * kOutpostAngularSpeed;
        return signed_speed >= min_speed && signed_speed <= max_speed;
    }

    auto center_jump_limit(const StateVector& state, const Outpost2dModel::Config& config) noexcept
        -> double {
        return std::hypot(state[kX], state[kY]) > config.center_jump_range
            ? config.center_jump_far
            : config.center_jump_near;
    }

    auto check_center_jump(const StateVector& prior, const StateVector& candidate,
        std::size_t correct_count, double xy_limit) noexcept -> bool {
        if (correct_count == 0) return true;
        return std::hypot(candidate[kX] - prior[kX], candidate[kY] - prior[kY]) <= xy_limit;
    }

    auto check_anchor_fit(const LayoutProjection& projected, int plate_index,
        const PlateVector& observed, double obs_height, double xy_limit) noexcept -> bool {
        if (!projected.plate_visible[static_cast<std::size_t>(plate_index)]) return false;
        const auto residual = PlateVector { observed - projected.plate_observation(plate_index) };
        if (!residual.allFinite()) return false;

        const auto pixel_limit = std::max(3.0, xy_limit * obs_height / kLightBarHeight);
        const auto limit_sq    = pixel_limit * pixel_limit;
        for (int i = 0; i < 4; ++i) {
            if (residual.segment<2>(i * 2).squaredNorm() > limit_sq) return false;
        }
        return true;
    }

    auto is_duplicate_bar(const std::vector<BarVector>& existing, const BarVector& candidate)
        -> bool {
        const auto tol = std::max(2.0, 0.15 * (candidate.head<2>() - candidate.tail<2>()).norm());
        const auto tol_sq = tol * tol;
        return std::ranges::any_of(existing, [&](const BarVector& prev) {
            return (candidate.head<2>() - prev.head<2>()).squaredNorm() < tol_sq
                && (candidate.tail<2>() - prev.tail<2>()).squaredNorm() < tol_sq;
        });
    }

    auto collect_candidate_bars(const Frame& frame, std::size_t anchor_armor_idx)
        -> std::vector<BarVector> {
        const auto& anchor = frame.armors[anchor_armor_idx];
        auto occupied      = std::vector<BarVector> {
            { anchor.tl.x, anchor.tl.y, anchor.bl.x, anchor.bl.y },
            { anchor.tr.x, anchor.tr.y, anchor.br.x, anchor.br.y },
        };
        auto candidates = std::vector<BarVector> { };

        const auto try_add = [&](const BarVector& pts) {
            if (!pts.allFinite() || is_duplicate_bar(occupied, pts)) return;
            occupied.push_back(pts);
            candidates.push_back(pts);
        };

        for (std::size_t i = 0; i < frame.armors.size(); ++i) {
            if (i == anchor_armor_idx) continue;
            const auto& other = frame.armors[i];
            if (other.genre != ArmorGenre::UNKNOWN && other.genre != frame.genre) continue;
            if (other.color != ArmorColor::DARK && other.color != frame.color) continue;
            try_add({ other.tl.x, other.tl.y, other.bl.x, other.bl.y });
            try_add({ other.tr.x, other.tr.y, other.br.x, other.br.y });
        }

        for (const auto& bar : frame.bars) {
            if (bar.genre != ArmorGenre::UNKNOWN && bar.genre != frame.genre) continue;
            if (bar.color != ArmorColor::DARK && bar.color != frame.color) continue;
            try_add({ bar.upper.x, bar.upper.y, bar.lower.x, bar.lower.y });
        }
        return candidates;
    }

    auto bar_match_distance(const BarVector& observed, const BarVector& predicted,
        double min_gate_px) noexcept -> std::optional<double> {
        const auto pred_vec = Eigen::Vector2d { predicted.head<2>() - predicted.tail<2>() };
        const auto obs_vec  = Eigen::Vector2d { observed.head<2>() - observed.tail<2>() };
        const auto pred_len = pred_vec.norm();
        const auto obs_len  = obs_vec.norm();
        if (pred_len <= 1.0) return std::nullopt;

        const auto gate    = std::max(min_gate_px, 0.5 * pred_len);
        const auto gate_sq = gate * gate;
        const auto up_err2 = (observed.head<2>() - predicted.head<2>()).squaredNorm();
        const auto lo_err2 = (observed.tail<2>() - predicted.tail<2>()).squaredNorm();

        if (obs_len < 0.5 * pred_len || obs_len > 1.5 * pred_len
            || obs_vec.dot(pred_vec) < 0.8 * obs_len * pred_len || up_err2 > gate_sq
            || lo_err2 > gate_sq) {
            return std::nullopt;
        }
        return (up_err2 + lo_err2) / gate_sq;
    }

    struct AnchorCandidate {
        std::size_t armor_idx = 0;
        int plate_idx         = 0;
        StateVector state     = StateVector::Zero();
        Covariance covariance = Covariance::Identity();
        double nll            = 0.0;
        double yaw            = 0.0;
        PlateVector observed  = PlateVector::Zero();
        double obs_height     = 0.0;
        double xy_limit       = 0.0;
        LayoutProjection projected;
    };

} // namespace

auto Branch::create(const Eigen::Vector3d& center, double yaw, Mode branch_mode,
    const Outpost2dModel::Config& config) noexcept -> Branch {
    auto branch = Branch { };
    branch.x << center.x(), center.y(), center.z(), branch_mode.direction * kOutpostAngularSpeed,
        yaw;
    branch.P = Covariance::Zero();
    branch.P.diagonal() << config.init_cov_xy, config.init_cov_xy, config.init_cov_z,
        branch_mode.direction == 0 ? 0.0 : config.init_cov_speed, config.init_cov_angle;

    branch.mode          = branch_mode;
    branch.current_index = branch_mode.reference;
    branch.last_yaw      = yaw;
    branch.since_correct = 0.0;
    branch.correct_count = 0;
    return branch;
}

auto Branch::predict(double dt, const Outpost2dModel::Config& config) noexcept -> void {
    since_correct += dt;
    x[kA] = util::normalize_angle(x[kA] + x[kW] * dt);

    auto jacobian    = Covariance { Covariance::Identity() };
    jacobian(kA, kW) = dt;

    auto noise    = Covariance { Covariance::Zero() };
    noise(kX, kX) = config.noise_xy * dt;
    noise(kY, kY) = config.noise_xy * dt;
    noise(kZ, kZ) = config.noise_z * dt;
    if (mode.direction == 0) {
        noise(kW, kW) = 0.0;
        noise(kA, kA) = config.noise_angle * dt;
    } else {
        noise(kW, kW) = config.noise_speed * dt;
        noise(kA, kA) = config.noise_angle * dt + config.noise_speed * dt * dt * dt / 3.0;
        noise(kA, kW) = config.noise_speed * dt * dt * 0.5;
        noise(kW, kA) = noise(kA, kW);
    }

    P = (jacobian * P * jacobian.transpose() + noise).eval();
    P = (0.5 * (P + P.transpose())).eval();
}

auto Branch::evaluate(const Frame& frame, const Outpost2dModel::Config& config) const
    -> std::optional<Update> {
    if (frame.armors.empty()) return std::nullopt;

    const auto prior_proj =
        project_layout(frame.camera, x, mode.reference, frame.genre, frame.color, config);
    const auto pixel_var   = config.noise_pixel * config.noise_pixel;
    const auto noise_plate = PlateNoise { PlateNoise::Identity() * pixel_var };
    const auto gate_plate  = config.gate_chi2_per_dim * 8.0;
    const auto switch_min  = util::deg2rad(config.plate_switch_yaw_min);

    // 第 1 步：完整装甲板 8 维锚定更新
    auto anchor = std::optional<AnchorCandidate> { };
    for (std::size_t a_idx = 0; a_idx < frame.armors.size(); ++a_idx) {
        const auto observed = armor_observation(frame.armors[a_idx]);
        if (!observed.allFinite()) continue;
        const auto obs_height = armor_pixel_height(observed);

        for (int k = 0; k < kPlateCount; ++k) {
            if (!prior_proj.plate_visible[static_cast<std::size_t>(k)]) continue;
            if (mode.direction == 0 && k != current_index) continue;

            const auto innovation = PlateVector { observed - prior_proj.plate_observation(k) };
            const auto jacobian   = prior_proj.plate_jacobian(k);
            auto res =
                util::gated_update<5, 8>(x, P, innovation, jacobian, noise_plate, gate_plate);
            if (!res) continue;

            if (!check_speed_and_phase(x, res->state, mode, config)) continue;

            const auto [delta_yaw, _] = OutpostLayout::offset(k, mode.reference);
            const auto plate_yaw      = util::normalize_angle(res->state[kA] + delta_yaw);
            if (k != current_index) {
                const auto travel = std::abs(x[kW]) * since_correct;
                if (travel < switch_min
                    && std::abs(util::normalize_angle(plate_yaw - last_yaw)) < switch_min) {
                    continue;
                }
            }

            const auto xy_limit = center_jump_limit(res->state, config);
            if (!check_center_jump(x, res->state, correct_count, xy_limit)) continue;

            auto post_proj = project_layout(
                frame.camera, res->state, mode.reference, frame.genre, frame.color, config);
            if (!check_anchor_fit(post_proj, k, observed, obs_height, xy_limit)) continue;

            if (!anchor || res->nll < anchor->nll) {
                anchor = AnchorCandidate {
                    .armor_idx  = a_idx,
                    .plate_idx  = k,
                    .state      = res->state,
                    .covariance = res->covariance,
                    .nll        = res->nll,
                    .yaw        = plate_yaw,
                    .observed   = observed,
                    .obs_height = obs_height,
                    .xy_limit   = xy_limit,
                    .projected  = std::move(post_proj),
                };
            }
        }
    }
    if (!anchor) return std::nullopt;

    const auto& anchor_armor = frame.armors[anchor->armor_idx];
    auto tracked             = std::vector<Outpost2dModel::Addition::Tracked> {
        { anchor->plate_idx * 2, Point2d { anchor_armor.tl } },
        { anchor->plate_idx * 2 + 1, Point2d { anchor_armor.tr } },
    };

    // 第 2 步：邻板可见单灯条匈牙利指派与一次性堆叠更新
    auto pred_bars = std::vector<int> { };
    for (int b = 0; b < kBarCount; ++b) {
        if (b / 2 == anchor->plate_idx) continue;
        if (anchor->projected.bar_visible[static_cast<std::size_t>(b)]) pred_bars.push_back(b);
    }
    const auto cand_bars = collect_candidate_bars(frame, anchor->armor_idx);

    auto final_state   = anchor->state;
    auto final_cov     = anchor->covariance;
    auto final_yaw     = anchor->yaw;
    auto nll_bars      = 0.0;
    auto matched_count = std::size_t { 0 };

    if (!pred_bars.empty() && !cand_bars.empty()) {
        constexpr auto kInvalidCost = 100.0;
        const auto dim   = static_cast<int>(std::max(pred_bars.size(), cand_bars.size()));
        auto cost_matrix = Eigen::MatrixXd::Constant(dim, dim, kInvalidCost).eval();

        for (std::size_t i = 0; i < pred_bars.size(); ++i) {
            const auto bar_id     = static_cast<std::size_t>(pred_bars[i]);
            const auto& predicted = anchor->projected.bar_uv[bar_id];
            for (std::size_t j = 0; j < cand_bars.size(); ++j) {
                if (const auto dist =
                        bar_match_distance(cand_bars[j], predicted, config.bar_gate_px)) {
                    cost_matrix(static_cast<int>(i), static_cast<int>(j)) = *dist;
                }
            }
        }

        const auto assignment = util::hungarian(cost_matrix);
        auto matched_pairs    = std::vector<std::pair<int, std::size_t>> { };
        for (std::size_t i = 0; i < pred_bars.size(); ++i) {
            const auto assigned_col = assignment[i];
            if (assigned_col < 0 || static_cast<std::size_t>(assigned_col) >= cand_bars.size()) {
                continue;
            }
            if (cost_matrix(static_cast<int>(i), assigned_col) >= kInvalidCost) continue;
            matched_pairs.emplace_back(pred_bars[i], static_cast<std::size_t>(assigned_col));
        }

        if (!matched_pairs.empty()) {
            const auto obs_dim = static_cast<int>(matched_pairs.size()) * 4;
            auto innovation    = Eigen::VectorXd { obs_dim };
            auto jacobian      = Eigen::Matrix<double, Eigen::Dynamic, 5> { obs_dim, 5 };

            for (std::size_t m = 0; m < matched_pairs.size(); ++m) {
                const auto [bar_id, cand_idx] = matched_pairs[m];
                const auto idx                = static_cast<std::size_t>(bar_id);
                const auto row                = static_cast<int>(m) * 4;
                innovation.segment<4>(row)    = cand_bars[cand_idx] - anchor->projected.bar_uv[idx];
                jacobian.middleRows<4>(row)   = anchor->projected.bar_jacobian[idx];
            }

            const auto noise_bars = Eigen::MatrixXd {
                Eigen::MatrixXd::Identity(obs_dim, obs_dim) * pixel_var,
            };
            const auto gate_bars = config.gate_chi2_per_dim * static_cast<double>(obs_dim);
            auto bar_res         = util::gated_update<5, Eigen::Dynamic>(
                anchor->state, anchor->covariance, innovation, jacobian, noise_bars, gate_bars);

            const auto unmatched_budget = static_cast<double>(matched_pairs.size())
                * (config.cost_miss + config.cost_clutter);
            if (bar_res && bar_res->nll < unmatched_budget
                && check_speed_and_phase(x, bar_res->state, mode, config)) {
                const auto bar_xy_limit = center_jump_limit(bar_res->state, config);
                if (check_center_jump(x, bar_res->state, correct_count, bar_xy_limit)) {
                    const auto bar_proj = project_layout(frame.camera, bar_res->state,
                        mode.reference, frame.genre, frame.color, config);
                    if (check_anchor_fit(bar_proj, anchor->plate_idx, anchor->observed,
                            anchor->obs_height, bar_xy_limit)) {
                        const auto [delta_yaw, _] =
                            OutpostLayout::offset(anchor->plate_idx, mode.reference);
                        final_state   = bar_res->state;
                        final_cov     = bar_res->covariance;
                        final_yaw     = util::normalize_angle(final_state[kA] + delta_yaw);
                        nll_bars      = bar_res->nll;
                        matched_count = matched_pairs.size();
                        for (const auto& [bar_id, cand_idx] : matched_pairs) {
                            tracked.push_back(
                                { bar_id, Point2d { cand_bars[cand_idx].head<2>() } });
                        }
                    }
                }
            }
        }
    }

    const auto n_miss     = pred_bars.size() - matched_count;
    const auto n_clutter  = cand_bars.size() - matched_count;
    const auto total_cost = anchor->nll + nll_bars + config.cost_miss * static_cast<double>(n_miss)
        + config.cost_clutter * static_cast<double>(n_clutter);

    return Update {
        .x       = final_state,
        .P       = final_cov,
        .index   = anchor->plate_idx,
        .yaw     = final_yaw,
        .cost    = total_cost,
        .tracked = std::move(tracked),
    };
}

auto Branch::apply(const Update& update) noexcept -> void {
    x             = update.x;
    P             = update.P;
    current_index = update.index;
    last_yaw      = update.yaw;
    since_correct = 0.0;
    correct_count += 1;
}

auto Branch::to_state() const noexcept -> Outpost2dModel::State {
    return Outpost2dModel::State {
        .x              = x[kX],
        .y              = x[kY],
        .z              = x[kZ],
        .rotation_speed = x[kW],
        .rotation_angle = x[kA],
        .index          = static_cast<std::uint8_t>(mode.reference),
    };
}

auto Branch::layout(ArmorGenre genre, ArmorColor color) const noexcept -> OutpostLayout {
    auto out  = OutpostLayout { };
    out.input = {
        .center          = Translation { Eigen::Vector3d { x[kX], x[kY], x[kZ] } },
        .yaw             = x[kA],
        .reference_index = mode.reference,
        .genre           = genre,
        .color           = color,
    };
    return out;
}

}
