#include "outpost2d.hpp"

#include "module/tracker/model/outpost2d_branch.hpp"
#include "module/tracker/model/outpost2d_seed.hpp"
#include "utility/math/angle.hpp"

using namespace rmcs;

auto Outpost2dModel::State::transition(double seconds) -> void {
    rotation_angle = util::normalize_angle(rotation_angle + rotation_speed * seconds);
}

auto Outpost2dModel::State::get_direction() const -> Point3d { return Point3d { x, y, z }; }

auto Outpost2dModel::State::get_rotation_speed() const -> double { return rotation_speed; }

auto Outpost2dModel::State::get_aimpoints() const -> std::vector<Point3d> {
    auto layout  = OutpostLayout { };
    layout.input = {
        .center          = Translation { Point3d { x, y, z } },
        .yaw             = rotation_angle,
        .reference_index = static_cast<int>(index),
    };
    const auto armors = layout.solve_armors();

    auto points = std::vector<Point3d> { };
    points.reserve(armors.size());
    for (const auto& armor : armors) {
        points.emplace_back(armor.translation);
    }
    return points;
}

namespace {

struct HypothesisSet {
    struct Entry {
        outpost2d::Branch branch;
        double score        = 0.0;
        std::int64_t losing = 0;
    };

    std::vector<Entry> entries;
    double elapsed           = 0.0;
    double since_any_correct = 0.0;
    std::size_t update_count = 0;

    auto spawn(const outpost2d::Seed& seed, const Outpost2dModel::Config& config) -> void {
        entries.clear();
        entries.reserve(outpost2d::kModes.size());
        for (const auto mode : outpost2d::kModes) {
            entries.push_back(Entry {
                .branch = outpost2d::Branch::create(seed.center, seed.yaw, mode, config),
                .score  = 0.0,
                .losing = 0,
            });
        }
        elapsed           = 0.0;
        since_any_correct = 0.0;
        update_count      = 0;
    }

    auto predict(double dt, const Outpost2dModel::Config& config) noexcept -> void {
        elapsed += dt;
        since_any_correct += dt;
        for (auto& entry : entries) {
            entry.branch.predict(dt, config);
        }
    }

    auto correct(const outpost2d::Frame& frame, const Outpost2dModel::Config& config)
        -> std::vector<Outpost2dModel::Addition::Tracked> {
        if (entries.empty()) return { };

        auto updates = std::vector<std::optional<outpost2d::Update>> { };
        updates.reserve(entries.size());
        auto min_cost = std::numeric_limits<double>::max();

        for (const auto& entry : entries) {
            auto candidate = entry.branch.evaluate(frame, config);
            if (candidate) min_cost = std::min(min_cost, candidate->cost);
            updates.push_back(std::move(candidate));
        }

        // 全部分支拒绝该帧时不更新分数，也不刷新有效校正时间
        if (min_cost == std::numeric_limits<double>::max()) return { };

        for (std::size_t i = 0; i < entries.size(); ++i) {
            auto& entry            = entries[i];
            const auto& update_opt = updates[i];
            const auto delta = update_opt ? std::min(update_opt->cost - min_cost, config.cost_cap)
                                          : config.cost_cap;
            entry.score      = config.score_decay * entry.score + delta;
            if (update_opt) entry.branch.apply(*update_opt);
        }

        const auto best_it   = std::ranges::min_element(entries, { }, &Entry::score);
        const auto best_idx  = static_cast<std::size_t>(best_it - entries.begin());
        const auto min_score = best_it->score;

        auto tracked = updates[best_idx] ? std::move(updates[best_idx]->tracked)
                                         : std::vector<Outpost2dModel::Addition::Tracked> { };

        for (auto& entry : entries) {
            entry.score -= min_score;
            entry.losing = entry.score > config.prune_score ? entry.losing + 1 : 0;
        }

        update_count += 1;
        since_any_correct = 0.0;

        if (static_cast<std::int64_t>(update_count) >= config.prune_min_updates
            && elapsed >= config.prune_min_elapsed && entries.size() > 1) {
            const auto* protected_ptr = &entries[best_idx];
            std::erase_if(entries, [&](const Entry& entry) {
                return &entry != protected_ptr && entry.losing >= config.prune_frames;
            });
        }
        return tracked;
    }

    auto best() const noexcept -> const outpost2d::Branch* {
        if (entries.empty()) return nullptr;
        return &std::ranges::min_element(entries, { }, &Entry::score)->branch;
    }

    auto converge(const Outpost2dModel::Config& config) const noexcept -> bool {
        const auto* top = best();
        if (!top) return false;
        if (static_cast<std::int64_t>(update_count) < config.converge_min_updates
            || elapsed < config.converge_min_elapsed) {
            return false;
        }
        if (config.converge_unique_mode) {
            if (entries.size() != 1) return false;
        } else {
            const auto dir   = top->mode.direction;
            const auto mixed = std::ranges::any_of(
                entries, [dir](const Entry& entry) { return entry.branch.mode.direction != dir; });
            if (mixed) return false;
        }

        const auto& cov = top->P;
        return cov(outpost2d::kX, outpost2d::kX) < config.converge_max_cov_xy
            && cov(outpost2d::kY, outpost2d::kY) < config.converge_max_cov_xy
            && cov(outpost2d::kA, outpost2d::kA) < config.converge_max_cov_angle;
    }

    auto diverged(const Outpost2dModel::Config& config) const noexcept -> bool {
        const auto* top = best();
        if (!top) return true;

        const auto& state = top->x;
        const auto& cov   = top->P;
        return since_any_correct > config.timeout_correct
            || cov(outpost2d::kX, outpost2d::kX) > 150.0
            || cov(outpost2d::kY, outpost2d::kY) > 150.0 || std::abs(state[outpost2d::kX]) > 15.0
            || std::abs(state[outpost2d::kY]) > 15.0
            || std::abs(state[outpost2d::kW]) > 10.0 * std::numbers::pi || !state.allFinite()
            || !cov.allFinite();
    }
};

} // namespace

struct Outpost2dModel::Impl {
    Config config;
    CameraFeature camera_feature { };
    util::PinholeCamera pinhole { };
    HypothesisSet hypotheses { };

    Armor2d metadata {
        .genre      = ArmorGenre::OUTPOST,
        .color      = ArmorColor::DARK,
        .shape      = ArmorShape::SMALL,
        .confidence = 0.0,
        .tl         = { },
        .tr         = { },
        .br         = { },
        .bl         = { },
        .center     = { },
    };

    mutable bool addition_dirty = true;
    mutable Addition addition { };

    explicit Impl(const Config& cfg) noexcept
        : config { cfg } { }

    auto configure_camera(std::array<double, 9> matrix, std::array<double, 5> coeff) noexcept
        -> void {
        camera_feature.from(matrix);
        camera_feature.from(coeff);
        pinhole        = util::PinholeCamera::from(camera_feature);
        addition_dirty = true;
    }

    auto update_transform(const Transform& transform) noexcept -> void {
        camera_feature.translation = transform.translation;
        camera_feature.orientation = transform.orientation;
        pinhole                    = util::PinholeCamera::from(camera_feature);
        addition_dirty             = true;
    }

    auto init(std::span<const Armor2d> armors) noexcept -> bool {
        const auto seed = outpost2d::make_seed(camera_feature, pinhole, armors, config);
        if (!seed) return false;

        hypotheses.spawn(*seed, config);
        metadata = seed->armor;
        addition.tracked.clear();
        addition_dirty = true;
        return true;
    }

    auto predict(double dt) noexcept -> void {
        hypotheses.predict(dt, config);
        addition.tracked.clear();
        addition_dirty = true;
    }

    auto correct(std::span<const Armor2d> armors, std::span<const Lightbar2d> lightbars) noexcept
        -> void {
        if (!armors.empty()) {
            metadata.genre = armors.front().genre;
            metadata.color = armors.front().color;
            metadata.shape = armors.front().shape;
        }
        const auto frame = outpost2d::Frame {
            .camera = pinhole,
            .armors = armors,
            .bars   = lightbars,
            .genre  = metadata.genre,
            .color  = metadata.color,
        };
        addition.tracked = hypotheses.correct(frame, config);
        addition_dirty   = true;
    }

    auto state() const noexcept -> State {
        if (const auto* top = hypotheses.best()) return top->to_state();

        constexpr auto kNaN = std::numeric_limits<double>::quiet_NaN();
        return State {
            .x              = kNaN,
            .y              = kNaN,
            .z              = kNaN,
            .rotation_speed = kNaN,
            .rotation_angle = kNaN,
            .index          = 0,
        };
    }

    auto full() const -> std::array<Armor3d, 3> {
        const auto* top = hypotheses.best();
        if (!top) return { };
        return top->layout(metadata.genre, metadata.color).solve_armors();
    }

    auto current() const -> std::optional<Armor3d> {
        const auto* top = hypotheses.best();
        if (!top) return std::nullopt;
        const auto armors = top->layout(metadata.genre, metadata.color).solve_armors();
        const auto idx    = top->current_index;
        if (idx < 0 || idx >= OutpostLayout::kPlateCount) return std::nullopt;
        return armors[static_cast<std::size_t>(idx)];
    }

    auto get_addition() const -> const Addition& {
        if (!addition_dirty) return addition;
        addition_dirty = false;

        const auto* top = hypotheses.best();
        if (!top) {
            addition.armors = { };
            return addition;
        }

        const auto bars = top->layout(metadata.genre, metadata.color).solve_lightbars();
        for (int i = 0; i < OutpostLayout::kPlateCount; ++i) {
            auto& armor      = addition.armors[static_cast<std::size_t>(i)];
            armor            = metadata;
            const auto left  = static_cast<std::size_t>(i) * 2;
            const auto right = left + 1;

            const auto tl = pinhole.project(bars[left].upper.make<Eigen::Vector3d>());
            const auto tr = pinhole.project(bars[right].upper.make<Eigen::Vector3d>());
            const auto br = pinhole.project(bars[right].lower.make<Eigen::Vector3d>());
            const auto bl = pinhole.project(bars[left].lower.make<Eigen::Vector3d>());

            if (tl && tr && br && bl) {
                armor.tl     = Point2d { tl->uv }.make<cv::Point2f>();
                armor.tr     = Point2d { tr->uv }.make<cv::Point2f>();
                armor.br     = Point2d { br->uv }.make<cv::Point2f>();
                armor.bl     = Point2d { bl->uv }.make<cv::Point2f>();
                armor.center = (armor.tl + armor.tr + armor.br + armor.bl) * 0.25f;
            } else {
                armor.tl     = { };
                armor.tr     = { };
                armor.br     = { };
                armor.bl     = { };
                armor.center = { };
            }
        }
        return addition;
    }
};

Outpost2dModel::Outpost2dModel() noexcept
    : Outpost2dModel { Config { } } { }

Outpost2dModel::Outpost2dModel(const Config& cfg) noexcept
    : pimpl { std::make_unique<Impl>(cfg) } { }

Outpost2dModel::~Outpost2dModel() noexcept = default;

auto Outpost2dModel::update_camera(
    std::array<double, 9> matrix, std::array<double, 5> coeff) noexcept -> void {
    pimpl->configure_camera(matrix, coeff);
}

auto Outpost2dModel::update_transform(const Transform& transform) noexcept -> void {
    pimpl->update_transform(transform);
}

auto Outpost2dModel::init(std::span<const Armor2d> armors) noexcept -> bool {
    return pimpl->init(armors);
}

auto Outpost2dModel::predict(double dt) noexcept -> void { pimpl->predict(dt); }

auto Outpost2dModel::correct(
    std::span<const Armor2d> armors, std::span<const Lightbar2d> lightbars) noexcept -> void {
    pimpl->correct(armors, lightbars);
}

auto Outpost2dModel::state() const noexcept -> State { return pimpl->state(); }

auto Outpost2dModel::full() const -> std::array<Armor3d, 3> { return pimpl->full(); }

auto Outpost2dModel::current() const -> std::optional<Armor3d> { return pimpl->current(); }

auto Outpost2dModel::addition() const -> const Addition& { return pimpl->get_addition(); }

auto Outpost2dModel::converge() const -> bool { return pimpl->hypotheses.converge(pimpl->config); }

auto Outpost2dModel::diverged() const -> bool { return pimpl->hypotheses.diverged(pimpl->config); }
