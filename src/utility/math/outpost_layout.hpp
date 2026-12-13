#pragma once

#include "utility/robot/armor.hpp"

namespace rmcs {

/// @NOTE:
///  前哨站三块装甲板按高度从高到低编号：0 最高、1 居中、2 最低。
///  俯视绕 +Z 轴逆时针旋转时编号递增（0 -> 1 -> 2 -> 0），相邻板相差 120°，
///  高度相差 kOutpostArmorHeightStep。
///  灯条编号：2*i 位于板局部 +Y 侧（正视装甲板时的图像左侧 tl/bl），
///  2*i+1 位于板局部 -Y 侧（正视装甲板时的图像右侧 tr/br）。
///  Input::center.z 与 Input::yaw 均以 reference_index 指定的参考板为基准。
struct OutpostLayout {
    static constexpr int kPlateCount = 3;
    static constexpr int kBarCount   = kPlateCount * 2;

    struct Input {
        Translation center;
        double yaw          = 0.0;
        int reference_index = 0;

        ArmorGenre genre = ArmorGenre::OUTPOST;
        ArmorColor color = ArmorColor::DARK;
    } input;

    static auto offset(int index, int reference_index) noexcept -> std::pair<double, double>;

    static auto from_armor(const Armor3d& armor, int reference_index = 0) noexcept -> Input;

    auto solve_armors() const -> std::array<Armor3d, kPlateCount>;
    auto solve_lightbars() const -> std::array<Lightbar3d, kBarCount>;
};

}
