#ifndef __VINS_TYPES_SPEED_BIAS_H__
#define __VINS_TYPES_SPEED_BIAS_H__

// IMU 状态块：速度 + 加速度计 bias + 陀螺仪 bias（9 维，优化变量）
// 切线顺序：[ dv(0..2), dba(3..5), dbg(6..8) ]

#include <iostream>
#include <string>

#include "types/rotation.h"

namespace vins {

struct SpeedBias {
    Vec3 m_v = Vec3::Zero();
    Vec3 m_ba = Vec3::Zero();
    Vec3 m_bg = Vec3::Zero();

    SpeedBias();
    SpeedBias(const Vec3 &v, const Vec3 &ba, const Vec3 &bg);

    void boxPlus(const Eigen::Matrix<double, 9, 1> &delta);
    Eigen::Matrix<double, 9, 1> boxMinus(const SpeedBias &other) const;

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const SpeedBias &sb);

}  // namespace vins

#endif  // __VINS_TYPES_SPEED_BIAS_H__
