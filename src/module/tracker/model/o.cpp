#include "o.hpp"

#include "utility/math/angle.hpp"
#include "utility/math/conversion.hpp"
#include "utility/math/outpost2d.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"
#include "utility/robot/constant.hpp"

#include <unordered_map>

#include <opencv2/calib3d.hpp>

using namespace rmcs;

namespace {

constexpr auto kPlateCount = 3;
constexpr auto kBarCount   = kPlateCount * 2;
constexpr auto kAngleStep  = 2.0 * std::numbers::pi / kPlateCount;
constexpr auto kViewFull   = util::deg2rad(70.0);
constexpr auto kViewSide   = util::deg2rad(90.0);
constexpr auto kMinDepth   = 0.1;

// center.z 和 yaw 都以第一帧关联的参考板为基准。
auto make_solution(const Eigen::Vector3d& center, double yaw, int reference_index)
    -> Outpost2dSolution {
    auto solution         = Outpost2dSolution { };
    solution.input.center = center;
    solution.input.toward =
        Eigen::Quaterniond { Eigen::AngleAxisd { yaw, Eigen::Vector3d::UnitZ() } };
    solution.input.abs_ref_index = reference_index;
    return solution;
}

} // namespace

auto Outpost2dModelTest::State::transition(double seconds) -> void {
    rotation_angle = util::normalize_angle(rotation_angle + rotation_speed * seconds);
}

auto Outpost2dModelTest::State::get_direction() const -> Point3d { return Point3d { x, y, z }; }

auto Outpost2dModelTest::State::get_rotation_speed() const -> double { return rotation_speed; }

auto Outpost2dModelTest::State::get_aimpoints() const -> std::vector<Point3d> {
    auto solution = make_solution({ x, y, z }, rotation_angle, index);
    auto points   = std::vector<Point3d> { };
    points.reserve(kPlateCount);
    for (const auto& armor : solution.solve_armors())
        points.emplace_back(armor.translation);
    return points;
}

struct Outpost2dModelTest::Impl {
    using StateVector         = Eigen::Matrix<double, 5, 1>;
    using Covariance          = Eigen::Matrix<double, 5, 5>;
    using ObservationVector   = Eigen::Matrix<double, 8, 1>;
    using ObservationJacobian = Eigen::Matrix<double, 8, 5>;

    static constexpr auto kStateX = 0;
    static constexpr auto kStateY = 1;
    static constexpr auto kStateZ = 2;
    static constexpr auto kStateW = 3;
    static constexpr auto kStateA = 4;

    struct Context {
        StateVector posteriors_state     = StateVector::Zero();
        Covariance posteriors_covariance = Covariance::Identity();

        // 相位和高度以参考板为基准，当前关联板可以随观测切换。
        int reference_index       = 0;
        int current_index         = 0;
        int direction             = 0;
        double last_yaw           = 0.0;
        std::size_t correct_count = 0;

        auto get_state() const noexcept -> State {
            return State {
                .x              = posteriors_state[kStateX],
                .y              = posteriors_state[kStateY],
                .z              = posteriors_state[kStateZ],
                .rotation_speed = posteriors_state[kStateW],
                .rotation_angle = posteriors_state[kStateA],
                .index          = static_cast<std::uint8_t>(reference_index),
            };
        }
    };

    struct Observable {
        CameraFeature feature { };
        std::array<Eigen::Vector2d, kBarCount> upper2d;
        std::array<Eigen::Vector2d, kBarCount> lower2d;
        std::array<Eigen::Vector3d, kBarCount> upper3d;
        std::array<Eigen::Vector3d, kBarCount> lower3d;
        std::array<bool, kBarCount> visible;

        explicit Observable(const CameraFeature& camera)
            : feature { camera } {
            std::ranges::fill(upper2d, Eigen::Vector2d::Zero());
            std::ranges::fill(lower2d, Eigen::Vector2d::Zero());
            std::ranges::fill(upper3d, Eigen::Vector3d::Zero());
            std::ranges::fill(lower3d, Eigen::Vector3d::Zero());
            visible.fill(false);
        }

        // 几何工具给出世界系端点。按板投影时，同时保留相机 ROS 系端点供雅可比使用。
        auto update(const Eigen::Vector3d& center, double yaw, int reference_index) -> void {
            auto solution              = make_solution(center, yaw, reference_index);
            const auto armors          = solution.solve_armors();
            const auto bars            = solution.solve_lightbars();
            const auto camera_rotation = feature.orientation.make<Eigen::Quaterniond>().conjugate();
            const auto camera_position = feature.translation.make<Eigen::Vector3d>();

            std::ranges::fill(upper2d, Eigen::Vector2d::Zero());
            std::ranges::fill(lower2d, Eigen::Vector2d::Zero());
            visible.fill(false);

            for (int i = 0; i < kBarCount; ++i) {
                upper3d[i] =
                    camera_rotation * (bars[i].upper.make<Eigen::Vector3d>() - camera_position);
                lower3d[i] =
                    camera_rotation * (bars[i].lower.make<Eigen::Vector3d>() - camera_position);
            }

            for (int i = 0; i < kPlateCount; ++i) {
                const auto left  = i * 2;
                const auto right = left + 1;
                if (!project_plate(left, right)) continue;
                update_visibility(armors[i], camera_position, left, right);
            }
        }

        auto project_plate(int left, int right) -> bool {
            const auto points_camera = endpoints(left, right);
            auto points_optical      = std::array<cv::Point3d, 4> { };
            for (std::size_t i = 0; i < points_camera.size(); ++i) {
                if (points_camera[i].x() < kMinDepth) return false;
                const auto optical = util::ros2opencv_position(points_camera[i]);
                points_optical[i]  = { optical.x(), optical.y(), optical.z() };
            }

            auto pixels     = std::vector<cv::Point2d> { };
            const auto zero = cv::Vec3d { 0.0, 0.0, 0.0 };
            cv::projectPoints(
                points_optical, zero, zero, feature.intrinsic(), feature.distortion(), pixels);
            if (pixels.size() != points_optical.size()
                || !std::ranges::all_of(
                    pixels, [](const auto& p) { return std::isfinite(p.x) && std::isfinite(p.y); }))
                return false;

            upper2d[left] << pixels[0].x, pixels[0].y;
            upper2d[right] << pixels[1].x, pixels[1].y;
            lower2d[right] << pixels[2].x, pixels[2].y;
            lower2d[left] << pixels[3].x, pixels[3].y;
            return true;
        }

        auto update_visibility(const Armor3d& armor, const Eigen::Vector3d& camera_position,
            int left, int right) -> void {
            const auto orientation = armor.orientation.make<Eigen::Quaterniond>();
            const auto facing_out  = Eigen::Vector3d { -(orientation * Eigen::Vector3d::UnitX()) };
            const auto toward_camera = Eigen::Vector3d {
                (camera_position - armor.translation.make<Eigen::Vector3d>()).normalized(),
            };
            const auto angle = std::acos(std::clamp(facing_out.dot(toward_camera), -1.0, 1.0));
            if (angle >= kViewSide) return;
            if (angle < kViewFull) {
                visible[left]  = true;
                visible[right] = true;
            } else {
                const auto y_axis = Eigen::Vector3d { orientation * Eigen::Vector3d::UnitY() };
                visible[toward_camera.dot(y_axis) > 0.0 ? right : left] = true;
            }
        }

        auto endpoints(int left, int right) const -> std::array<Eigen::Vector3d, 4> {
            return { upper3d[left], upper3d[right], lower3d[right], lower3d[left] };
        }

        auto visible_lightbars() const noexcept {
            auto result = std::vector<int> { };
            for (int i = 0; i < kBarCount; ++i)
                if (visible[i]) result.push_back(i);
            return result;
        }

        auto visible_armors() const noexcept {
            auto result = std::vector<int> { };
            for (int i = 0; i < kPlateCount; ++i)
                if (visible[i * 2] && visible[i * 2 + 1]) result.push_back(i);
            return result;
        }
    };

    struct Correction {
        StateVector state;
        Covariance covariance;
        double cost;
        double yaw;
        int index;
        std::vector<Addition::Tracked> tracked;
    };

    struct FilterConfig {
        Covariance noise_process = Covariance::Zero();
        Covariance noise_pose    = Covariance::Zero();
        double switch_yaw;

        explicit FilterConfig(const Config& config)
            : switch_yaw { util::deg2rad(config.plate_switch_yaw_min) } {
            noise_process.diagonal() << config.process_noise_xy, config.process_noise_xy,
                config.process_noise_z, config.process_noise_speed, config.process_noise_angle;
            noise_pose.diagonal() << config.observation_noise_xy, config.observation_noise_xy,
                config.observation_noise_z, 0.0, config.observation_noise_yaw;
        }
    };

    static auto armor_points(const Armor2d& armor) -> ObservationVector {
        auto points = ObservationVector { };
        points << armor.tl.x, armor.tl.y, armor.tr.x, armor.tr.y, armor.br.x, armor.br.y,
            armor.bl.x, armor.bl.y;
        return points;
    }

    static auto make_observation(const Observable& observed, int index) -> ObservationVector {
        const auto left_id  = index * 2;
        const auto right_id = left_id + 1;
        auto points         = ObservationVector { };
        points << observed.upper2d[left_id], observed.upper2d[right_id], observed.lower2d[right_id],
            observed.lower2d[left_id];
        return points;
    }

    static auto make_observation_jacobian(
        const Context& model, const Observable& observed, int index) -> ObservationJacobian {
        const auto left_id       = index * 2;
        const auto right_id      = left_id + 1;
        const auto points_camera = observed.endpoints(left_id, right_id);
        const auto& feature      = observed.feature;
        const auto camera_rotation =
            feature.orientation.make<Eigen::Quaterniond>().conjugate().toRotationMatrix();
        const auto camera_position = feature.translation.make<Eigen::Vector3d>();
        const auto center          = Eigen::Vector3d { model.posteriors_state.head<3>() };
        const auto world_to_optical =
            Eigen::Matrix3d { util::kCoordTransformMatrix.transpose() * camera_rotation };

        // 由端点缓存单独求投影雅可比，保留畸变项，与 update() 的像素投影一致。
        auto optical_points = std::vector<cv::Point3d> { };
        for (const auto& point : points_camera) {
            const auto optical = util::ros2opencv_position(point);
            optical_points.emplace_back(optical.x(), optical.y(), optical.z());
        }
        auto projected           = std::vector<cv::Point2d> { };
        auto projection_jacobian = cv::Mat { };
        const auto zero          = cv::Vec3d { 0.0, 0.0, 0.0 };
        cv::projectPoints(optical_points, zero, zero, feature.intrinsic(), feature.distortion(),
            projected, projection_jacobian);

        auto jacobian = ObservationJacobian { };
        for (int i = 0; i < 4; ++i) {
            const auto point_world = Eigen::Vector3d {
                camera_rotation.transpose() * points_camera[i] + camera_position,
            };
            auto position_jacobian = Eigen::Matrix<double, 3, 5>::Zero().eval();
            position_jacobian.block<3, 3>(0, kStateX).setIdentity();
            position_jacobian.col(kStateA) = Eigen::Vector3d::UnitZ().cross(point_world - center);

            auto pixel_jacobian = Eigen::Matrix<double, 2, 3> { };
            for (int row = 0; row < 2; ++row) {
                for (int col = 0; col < 3; ++col) {
                    pixel_jacobian(row, col) = projection_jacobian.at<double>(2 * i + row, 3 + col);
                }
            }
            jacobian.block<2, 5>(2 * i, 0) = pixel_jacobian * world_to_optical * position_jacobian;
        }
        return jacobian;
    }

    // 单个模型负责本分支的预测、观测关联和校正。
    struct Model {
        Context context;
        std::vector<Addition::Tracked> tracked;

        Model(const StateVector& seed, int reference_index, int direction) {
            context.posteriors_state          = seed;
            context.posteriors_state[kStateW] = direction * kOutpostAngularSpeed;
            context.posteriors_covariance.diagonal() << 1.0, 1.0, 0.04, direction == 0 ? 0.0 : 0.04,
                0.4;
            context.reference_index = reference_index;
            context.current_index   = reference_index;
            context.direction       = direction;
            context.last_yaw        = seed[kStateA];
        }

        auto predict(double dt, const FilterConfig& filter) noexcept -> void {
            auto& state    = context.posteriors_state;
            state[kStateA] = util::normalize_angle(state[kStateA] + state[kStateW] * dt);

            auto jacobian              = Covariance { Covariance::Identity() };
            jacobian(kStateA, kStateW) = dt;
            auto noise                 = Covariance { filter.noise_process * dt };
            if (context.direction == 0) {
                noise(kStateW, kStateW) = 0.0;
                noise(kStateA, kStateA) = 0.0;
            } else {
                const auto speed_noise = filter.noise_process(kStateW, kStateW);
                noise(kStateA, kStateA) += speed_noise * dt * dt * dt / 3.0;
                noise(kStateA, kStateW) = noise(kStateW, kStateA) = speed_noise * dt * dt / 2.0;
            }
            context.posteriors_covariance =
                (jacobian * context.posteriors_covariance * jacobian.transpose() + noise).eval();
            tracked.clear();
        }

        auto correct(const Armor2d& armor, std::span<const Lightbar2d> lightbars,
            const ObservationVector& points, const CameraFeature& camera,
            const FilterConfig& filter, double since_correct) -> std::optional<double> {
            tracked.clear();
            auto observable = Observable { camera };
            observable.update(context.posteriors_state.head<3>(), context.posteriors_state[kStateA],
                context.reference_index);

            auto best = std::optional<Correction> { };
            for (const auto index : observable.visible_armors()) {
                if (context.direction == 0 && index != context.current_index) continue;

                const auto jacobian = make_observation_jacobian(context, observable, index);
                const auto innovation =
                    ObservationVector { points - make_observation(observable, index) };
                auto candidate =
                    evaluate(context, innovation, jacobian, index, filter, since_correct);
                if (!candidate) continue;

                correct_lightbars(*candidate, observable, armor, lightbars, filter, since_correct);
                if (!validate_correction(context, observable, *candidate, points)) continue;
                if (!best || candidate->cost < best->cost) best = std::move(candidate);
            }
            if (!best) return std::nullopt;

            context.posteriors_state      = best->state;
            context.posteriors_covariance = best->covariance;
            context.current_index         = best->index;
            context.last_yaw              = best->yaw;
            ++context.correct_count;
            tracked = std::move(best->tracked);
            return best->cost;
        }

    private:
        template <int Size>
        static auto evaluate(const Context& model, const Eigen::Matrix<double, Size, 1>& innovation,
            const Eigen::Matrix<double, Size, 5>& jacobian, int index, const FilterConfig& filter,
            double since_correct) -> std::optional<Correction> {
            using ObservationNoise = Eigen::Matrix<double, Size, Size>;
            using KalmanGain       = Eigen::Matrix<double, 5, Size>;
            const auto& covariance = model.posteriors_covariance;
            // Config 保持米/弧度的语义，投影到像素域后再加角点自身的像素方差。
            const auto noise = ObservationNoise {
                jacobian * filter.noise_pose * jacobian.transpose() + ObservationNoise::Identity(),
            };
            const auto innovation_covariance = ObservationNoise {
                jacobian * covariance * jacobian.transpose() + noise,
            };
            const auto decomposition = innovation_covariance.ldlt();
            if (!decomposition.isPositive()) return std::nullopt;
            const auto distance  = innovation.dot(decomposition.solve(innovation));
            constexpr auto kGate = 10.0 * Size;
            if (!std::isfinite(distance) || distance > kGate) return std::nullopt;

            const auto gain = KalmanGain {
                decomposition.solve((covariance * jacobian.transpose()).transpose()).transpose(),
            };
            auto state = StateVector { model.posteriors_state + gain * innovation };
            if (!state.allFinite()) return std::nullopt;
            state[kStateA] = util::normalize_angle(state[kStateA]);
            // 相位修正超过半个板间隔，应重新关联，不能靠相位跳变来解释切板。
            if (std::abs(util::normalize_angle(state[kStateA] - model.posteriors_state[kStateA]))
                > 0.5 * kAngleStep)
                return std::nullopt;
            if (model.direction == 0) {
                state[kStateW] = 0.0;
            } else {
                // 分支不能靠变号或退化成零速来解释另一种旋向/静止模型。
                state[kStateW] = model.direction
                    * std::clamp(model.direction * state[kStateW], 0.5 * kOutpostAngularSpeed,
                        1.5 * kOutpostAngularSpeed);
            }

            const auto yaw = util::normalize_angle(
                state[kStateA] + (index - model.reference_index) * kAngleStep);
            if (index != model.current_index) {
                const auto threshold = filter.switch_yaw;
                const auto travel    = std::abs(model.posteriors_state[kStateW]) * since_correct;
                // 短间隔内必须有真实的观测朝向跳变；长时间失帧则直接按预测相位重关联。
                if (travel < threshold
                    && std::abs(util::normalize_angle(yaw - model.last_yaw)) < threshold)
                    return std::nullopt;
            }

            const auto complement     = Covariance { Covariance::Identity() - gain * jacobian };
            auto posterior_covariance = Covariance {
                complement * covariance * complement.transpose() + gain * noise * gain.transpose(),
            };
            posterior_covariance =
                (0.5 * (posterior_covariance + posterior_covariance.transpose())).eval();
            const auto cost = 0.5 * (distance + decomposition.vectorD().array().log().sum());
            if (!std::isfinite(cost)) return std::nullopt;
            return Correction { state, posterior_covariance, cost, yaw, index, { } };
        }

        auto correct_lightbars(Correction& correction, const Observable& observable,
            const Armor2d& armor, std::span<const Lightbar2d> lightbars, const FilterConfig& filter,
            double since_correct) const -> void {
            const auto left_id = correction.index * 2;
            correction.tracked.push_back({ left_id, Point2d { armor.tl } });
            correction.tracked.push_back({ left_id + 1, Point2d { armor.tr } });
            if (lightbars.empty()) return;

            auto posterior                  = context;
            posterior.posteriors_state      = correction.state;
            posterior.posteriors_covariance = correction.covariance;
            posterior.current_index         = correction.index;
            posterior.last_yaw              = correction.yaw;
            auto projected                  = observable;
            projected.update(
                correction.state.head<3>(), correction.state[kStateA], context.reference_index);

            // 完整板锚定后，只关联其余可见灯条。前哨站有高度差，不能仅按像素 x 排序编号。
            auto measured = std::vector<Eigen::Vector4d> {
                { armor.tl.x, armor.tl.y, armor.bl.x, armor.bl.y },
                { armor.tr.x, armor.tr.y, armor.br.x, armor.br.y },
            };
            const auto duplicate = [&](const Eigen::Vector4d& points) {
                const auto tolerance =
                    std::max(2.0, 0.15 * (points.head<2>() - points.tail<2>()).norm());
                return std::ranges::any_of(measured, [&](const Eigen::Vector4d& previous) {
                    return (points.head<2>() - previous.head<2>()).squaredNorm()
                        < tolerance * tolerance
                        && (points.tail<2>() - previous.tail<2>()).squaredNorm()
                        < tolerance * tolerance;
                });
            };
            const auto match_error = [&](const Eigen::Vector4d& points, int id) {
                const auto predicted =
                    Eigen::Vector2d { projected.upper2d[id] - projected.lower2d[id] };
                const auto observed    = Eigen::Vector2d { points.head<2>() - points.tail<2>() };
                const auto length      = predicted.norm();
                const auto gate        = std::max(3.0, 0.5 * length);
                const auto upper_error = (points.head<2>() - projected.upper2d[id]).squaredNorm();
                const auto lower_error = (points.tail<2>() - projected.lower2d[id]).squaredNorm();
                if (observed.norm() < 0.5 * length || observed.norm() > 1.5 * length
                    || observed.dot(predicted) < 0.8 * observed.norm() * length
                    || upper_error > gate * gate || lower_error > gate * gate)
                    return std::numeric_limits<double>::infinity();
                return (upper_error + lower_error) / (gate * gate);
            };
            struct Match {
                Eigen::Vector4d points;
                double error;
                int id;
            };
            auto matches = std::vector<Match> { };
            for (const auto& lightbar : lightbars) {
                if (lightbar.genre != ArmorGenre::UNKNOWN && lightbar.genre != armor.genre)
                    continue;
                if (lightbar.color != ArmorColor::DARK && lightbar.color != armor.color) continue;
                const auto points = Eigen::Vector4d {
                    lightbar.upper.x,
                    lightbar.upper.y,
                    lightbar.lower.x,
                    lightbar.lower.y,
                };
                if (!points.allFinite() || duplicate(points)) continue;
                for (const auto id : projected.visible_lightbars()) {
                    if (id / 2 == correction.index) continue;
                    const auto error = match_error(points, id);
                    if (std::isfinite(error)) matches.push_back({ points, error, id });
                }
            }
            std::ranges::sort(matches, [](const auto& a, const auto& b) {
                if (a.error != b.error) return a.error < b.error;
                if (a.id != b.id) return a.id < b.id;
                return std::lexicographical_compare(
                    a.points.data(), a.points.data() + 4, b.points.data(), b.points.data() + 4);
            });

            auto used = std::array<bool, kBarCount> { };
            for (const auto& match : matches) {
                const auto id = match.id;
                if (used[id] || duplicate(match.points) || !projected.visible[id]
                    || !std::isfinite(match_error(match.points, id)))
                    continue;
                const auto armor_jacobian = make_observation_jacobian(posterior, projected, id / 2);
                auto jacobian             = Eigen::Matrix<double, 4, 5> { };
                jacobian.topRows<2>()     = armor_jacobian.middleRows<2>(id % 2 == 0 ? 0 : 2);
                jacobian.bottomRows<2>()  = armor_jacobian.middleRows<2>(id % 2 == 0 ? 6 : 4);
                auto innovation           = Eigen::Vector4d { };
                innovation << match.points.head<2>() - projected.upper2d[id],
                    match.points.tail<2>() - projected.lower2d[id];
                const auto refined = evaluate(
                    posterior, innovation, jacobian, correction.index, filter, since_correct);
                // 与未匹配的固定代价比较，避免只使用完整板的分支因观测更少而占优。
                constexpr auto kUnmatchedCost = 20.0;
                if (!refined || refined->cost >= kUnmatchedCost) continue;
                correction.state      = refined->state;
                correction.covariance = refined->covariance;
                correction.yaw        = refined->yaw;
                correction.cost += refined->cost - kUnmatchedCost;
                correction.tracked.push_back({ id, Point2d { match.points.head<2>() } });
                used[id] = true;
                measured.push_back(match.points);
                posterior.posteriors_state      = correction.state;
                posterior.posteriors_covariance = correction.covariance;
                posterior.last_yaw              = correction.yaw;
                projected.update(
                    correction.state.head<3>(), correction.state[kStateA], context.reference_index);
            }
        }

        static auto validate_correction(const Context& model, const Observable& observable,
            const Correction& correction, const ObservationVector& points) -> bool {
            const auto& prior = model.posteriors_state;
            const auto& state = correction.state;
            const auto xy_error =
                std::hypot(state[kStateX] - prior[kStateX], state[kStateY] - prior[kStateY]);
            const auto xy_limit = std::hypot(state[kStateX], state[kStateY]) > 5.0 ? 0.20 : 0.10;
            // 初次校正允许修正 PnP 初值，之后沿用旧前哨站的中心跳变门禁。
            if (model.correct_count > 0 && xy_error > xy_limit) return false;

            auto projected = observable;
            projected.update(state.head<3>(), state[kStateA], model.reference_index);
            const auto innovation = ObservationVector {
                points - make_observation(projected, correction.index),
            };
            if (!innovation.allFinite()) return false;

            // 校正后必须实际拟合完整板，不能只凭马氏距离小就刷新有效观测时间。
            const auto height = 0.5
                * ((points.segment<2>(0) - points.segment<2>(6)).norm()
                    + (points.segment<2>(2) - points.segment<2>(4)).norm());
            // 用灯条像素尺度换算位置容差，门限不随滤波协方差放大。
            const auto pixel_limit = std::max(3.0, xy_limit * height / kLightBarHeight);
            for (int i = 0; i < 4; ++i) {
                if (innovation.segment<2>(i * 2).squaredNorm() > pixel_limit * pixel_limit)
                    return false;
            }
            return true;
        }
    };

    struct Hypothesis {
        Model model;
        double score            = 0.0;
        std::size_t prune_count = 0;
    };

    // 只有管理器持有七个假设。ID 固定对应参考板层级和旋向。
    struct HypothesisManager {
        enum class Id : std::uint8_t {
            Still = 0,
            UpAnti,
            MiddleAnti,
            LowAnti,
            Up,
            Middle,
            Low,
        };

        struct Branch {
            Id id;
            int reference_index;
            int direction;
        };

        static constexpr auto kBranches = std::array {
            Branch { Id::Still, 1, 0 }, // 单块静止板的绝对层级不可辨，约定为中板。
            Branch { Id::UpAnti, 0, +1 },
            Branch { Id::MiddleAnti, 1, +1 },
            Branch { Id::LowAnti, 2, +1 },
            Branch { Id::Up, 0, -1 },
            Branch { Id::Middle, 1, -1 },
            Branch { Id::Low, 2, -1 },
        };

        std::unordered_map<Id, Hypothesis> hypotheses;
        double elapsed           = 0.0;
        double since_correct     = 0.0;
        std::size_t update_count = 0;

        auto init(const StateVector& seed) -> void {
            hypotheses.clear();
            hypotheses.reserve(kBranches.size());
            for (const auto& [id, reference_index, direction] : kBranches)
                hypotheses.emplace(id, Hypothesis { Model { seed, reference_index, direction } });
            elapsed       = 0.0;
            since_correct = 0.0;
            update_count  = 0;
        }

        auto predict(double dt, const FilterConfig& filter) -> void {
            if (hypotheses.empty() || !std::isfinite(dt) || dt < 0.0) return;
            elapsed += dt;
            since_correct += dt;
            for (auto& item : hypotheses)
                item.second.model.predict(dt, filter);
        }

        auto correct(const Armor2d& armor, std::span<const Lightbar2d> lightbars,
            const CameraFeature& camera, const FilterConfig& filter) -> bool {
            const auto points = armor_points(armor);
            auto costs        = std::array<std::optional<double>, kBranches.size()> { };
            auto min_cost     = std::numeric_limits<double>::infinity();
            for (auto& [id, hypothesis] : hypotheses) {
                auto& cost = costs[std::to_underlying(id)];
                cost       = hypothesis.model.correct(
                    armor, lightbars, points, camera, filter, since_correct);
                if (cost) min_cost = std::min(min_cost, *cost);
            }
            // 全部拒绝时，保留原分数并继续累计丢帧时间。
            if (!std::isfinite(min_cost)) return false;

            update_scores(costs, min_cost);
            ++update_count;
            since_correct = 0.0;
            if (update_count >= 15 && elapsed >= 0.5)
                std::erase_if(
                    hypotheses, [](const auto& item) { return item.second.prune_count >= 5; });
            return true;
        }

        auto best() const noexcept -> const Hypothesis* {
            const auto rank = [](Id id) {
                // 同分时沿用原模型的顺序，哈希表的迭代顺序不参与选择。
                return id == Id::Still ? kBranches.size() : std::to_underlying(id);
            };
            const auto found =
                std::ranges::min_element(hypotheses, [&](const auto& a, const auto& b) {
                    return std::pair { a.second.score, rank(a.first) }
                    < std::pair { b.second.score, rank(b.first) };
                });
            return found == hypotheses.end() ? nullptr : &found->second;
        }

        auto converge() const noexcept -> bool {
            if (hypotheses.size() != 1 || update_count < 10 || elapsed < 0.2) return false;
            const auto& covariance = best()->model.context.posteriors_covariance;
            return covariance(kStateX, kStateX) < 0.01 && covariance(kStateY, kStateY) < 0.01
                && covariance(kStateA, kStateA) < 0.01;
        }

        auto diverged() const noexcept -> bool {
            const auto* hypothesis = best();
            if (!hypothesis || since_correct > 0.5) return true;
            const auto& context    = hypothesis->model.context;
            const auto& state      = context.posteriors_state;
            const auto& covariance = context.posteriors_covariance;
            return !state.allFinite() || !covariance.allFinite()
                || covariance(kStateX, kStateX) > 150.0 || covariance(kStateY, kStateY) > 150.0
                || std::abs(state[kStateX]) > 15.0 || std::abs(state[kStateY]) > 15.0
                || std::abs(state[kStateW]) > 10.0 * std::numbers::pi;
        }

    private:
        auto update_scores(const std::array<std::optional<double>, kBranches.size()>& costs,
            double min_cost) -> void {
            constexpr auto kMaxCost = 8.0;
            for (auto& [id, hypothesis] : hypotheses) {
                const auto& cost    = costs[std::to_underlying(id)];
                const auto relative = cost ? std::min(*cost - min_cost, kMaxCost) : kMaxCost;
                hypothesis.score    = 0.98 * hypothesis.score + relative;
            }

            const auto min_score = best()->score;
            for (auto& item : hypotheses) {
                auto& hypothesis = item.second;
                hypothesis.score -= min_score;
                hypothesis.prune_count = hypothesis.score > 30.0 ? hypothesis.prune_count + 1 : 0;
            }
        }
    };

    FilterConfig filter;
    CameraFeature camera_feature { };
    HypothesisManager manager;
    Armor2d metadata { };
    Addition addition { };

    explicit Impl(const Config& config) noexcept
        : filter { config } { }

    auto configure_camera(std::array<double, 9> matrix, std::array<double, 5> coefficients) noexcept
        -> void {
        camera_feature.from(matrix);
        camera_feature.from(coefficients);
        update_addition();
    }

    auto update_transform(const Transform& transform) noexcept -> void {
        camera_feature.translation = transform.translation;
        camera_feature.orientation = transform.orientation;
        update_addition();
    }

    auto init(const Armor2d& armor) noexcept -> bool {
        const auto seed = make_seed(armor);
        if (!seed) return false;

        manager.init(*seed);
        metadata = armor;
        update_addition();
        return true;
    }

    auto predict(double dt) noexcept -> void {
        manager.predict(dt, filter);
        update_addition();
    }

    auto correct(const Armor2d& armor, std::span<const Lightbar2d> lightbars) noexcept -> void {
        if (manager.correct(armor, lightbars, camera_feature, filter)) metadata = armor;
        update_addition();
    }

    auto state() const noexcept -> State {
        const auto* best = manager.best();
        return best ? best->model.context.get_state() : State { };
    }

    auto full() const -> std::array<Armor3d, 3> {
        const auto* best = manager.best();
        if (!best) return { };

        const auto& context = best->model.context;
        const auto& state   = context.posteriors_state;
        auto solution = make_solution(state.head<3>(), state[kStateA], context.reference_index);
        solution.input.genre = metadata.genre;
        solution.input.color = metadata.color;
        return solution.solve_armors();
    }

    auto current() const -> Armor2d {
        const auto* best = manager.best();
        return best ? addition.armors[best->model.context.current_index] : Armor2d { };
    }

private:
    auto update_addition() -> void {
        const auto* best = manager.best();
        if (!best) return;

        const auto& context = best->model.context;
        const auto& state   = context.posteriors_state;
        auto observable     = Observable { camera_feature };
        observable.update(state.head<3>(), state[kStateA], context.reference_index);
        addition.tracked = best->model.tracked;
        for (int i = 0; i < kPlateCount; ++i) {
            auto& armor      = addition.armors[i];
            armor            = metadata;
            const auto left  = i * 2;
            const auto right = left + 1;
            armor.tl         = Point2d { observable.upper2d[left] }.make<cv::Point2f>();
            armor.tr         = Point2d { observable.upper2d[right] }.make<cv::Point2f>();
            armor.br         = Point2d { observable.lower2d[right] }.make<cv::Point2f>();
            armor.bl         = Point2d { observable.lower2d[left] }.make<cv::Point2f>();
            armor.center     = (armor.tl + armor.tr + armor.br + armor.bl) * 0.25f;
        }
    }

    auto refine_seed(const StateVector& state, const ObservationVector& points) const
        -> std::optional<std::pair<StateVector, double>> {
        auto seed             = Context { };
        seed.posteriors_state = state;
        auto observed         = Observable { camera_feature };
        observed.update(state.head<3>(), state[kStateA], seed.reference_index);
        if (!observed.visible[0] || !observed.visible[1]) return std::nullopt;
        auto error = (points - make_observation(observed, 0)).squaredNorm();
        for (int iteration = 0; iteration < 10; ++iteration) {
            const auto jacobian = make_observation_jacobian(seed, observed, 0);
            auto normal         = Covariance { jacobian.transpose() * jacobian };
            normal.diagonal().array() += 1e-3;
            const auto increment = StateVector {
                normal.ldlt().solve(
                    jacobian.transpose() * (points - make_observation(observed, 0))),
            };
            if (!increment.allFinite()) break;

            auto improved = false;
            for (const auto scale : { 1.0, 0.5, 0.25, 0.125 }) {
                auto trial = seed;
                trial.posteriors_state += scale * increment;
                auto projected = Observable { camera_feature };
                projected.update(trial.posteriors_state.head<3>(), trial.posteriors_state[kStateA],
                    trial.reference_index);
                if (!projected.visible[0] || !projected.visible[1]) continue;
                const auto trial_error = (points - make_observation(projected, 0)).squaredNorm();
                if (trial_error >= error) continue;
                seed     = trial;
                observed = std::move(projected);
                error    = trial_error;
                improved = true;
                break;
            }
            if (!improved) break;
        }
        seed.posteriors_state[kStateA] = util::normalize_angle(seed.posteriors_state[kStateA]);
        return std::pair { seed.posteriors_state, error };
    }

    auto make_seed(const Armor2d& armor) const -> std::optional<StateVector> {
        auto pnp                      = util::RobustPnpSolution { };
        pnp.input.feature             = camera_feature;
        pnp.input.armor2d             = armor;
        pnp.input.fixed_outpost_pitch = true;
        if (!pnp.solve()) return std::nullopt;

        const auto& armor3d        = pnp.result.armor3d;
        const auto orientation     = armor3d.orientation.make<Eigen::Quaterniond>();
        const auto translation     = armor3d.translation.make<Eigen::Vector3d>();
        const auto armor_to_center = Eigen::Vector3d {
            Eigen::AngleAxisd {
                -kPredictedOutpostArmorPitch, orientation * Eigen::Vector3d::UnitY() }
                * (orientation * Eigen::Vector3d::UnitX()),
        };
        const auto pnp_angle =
            util::normalize_angle(std::atan2(-armor_to_center.y(), -armor_to_center.x()));

        // 单板 PnP 的镜像解可能在固定 pitch 后反而更差，用同一组四点细化初始相位。
        const auto points          = armor_points(armor);
        const auto camera_position = camera_feature.translation.make<Eigen::Vector3d>();
        const auto facing          = std::atan2(
            camera_position.y() - translation.y(), camera_position.x() - translation.x());
        auto best_seed = std::optional<std::pair<StateVector, double>> { };
        for (const auto yaw : { pnp_angle, util::normalize_angle(2.0 * facing - pnp_angle) }) {
            auto state = StateVector { };
            state << translation.x() - kOutpostRadius * std::cos(yaw),
                translation.y() - kOutpostRadius * std::sin(yaw), translation.z(), 0.0, yaw;
            const auto seed = refine_seed(state, points);
            if (!seed || (best_seed && seed->second >= best_seed->second)) continue;
            best_seed = seed;
        }
        if (!best_seed) return std::nullopt;
        return best_seed->first;
    }
};

Outpost2dModelTest::Outpost2dModelTest() noexcept
    : Outpost2dModelTest { Config { } } { }

Outpost2dModelTest::Outpost2dModelTest(const Config& cfg) noexcept
    : pimpl { std::make_unique<Impl>(cfg) } { }

Outpost2dModelTest::~Outpost2dModelTest() noexcept = default;

auto Outpost2dModelTest::update_camera(
    std::array<double, 9> matrix, std::array<double, 5> coeff) noexcept -> void {
    pimpl->configure_camera(matrix, coeff);
}

auto Outpost2dModelTest::update_transform(const Transform& transform) noexcept -> void {
    pimpl->update_transform(transform);
}

auto Outpost2dModelTest::init(const Armor2d& armor) noexcept -> bool { return pimpl->init(armor); }

auto Outpost2dModelTest::predict(double dt) noexcept -> void { pimpl->predict(dt); }

auto Outpost2dModelTest::correct(
    const Armor2d& armor, std::span<const Lightbar2d> lightbars) noexcept -> void {
    pimpl->correct(armor, lightbars);
}

auto Outpost2dModelTest::state() noexcept -> State { return pimpl->state(); }

auto Outpost2dModelTest::full() const -> std::array<Armor3d, 3> { return pimpl->full(); }

auto Outpost2dModelTest::current() const -> Armor2d { return pimpl->current(); }

auto Outpost2dModelTest::addition() const -> const Addition& { return pimpl->addition; }

auto Outpost2dModelTest::converge() const -> bool { return pimpl->manager.converge(); }

auto Outpost2dModelTest::diverged() const -> bool { return pimpl->manager.diverged(); }
