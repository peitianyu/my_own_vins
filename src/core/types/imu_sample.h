#ifndef __VINS_TYPES_IMU_SAMPLE_H__
#define __VINS_TYPES_IMU_SAMPLE_H__

// IMU 单帧采样：时间戳(秒) + 角速度(rad/s) + 加速度(m/s^2)

#include <iostream>
#include <string>

#include "types/rotation.h"

namespace vins {

struct ImuSample {
    double m_time_stamp = 0.0;
    Vec3 m_gyro = Vec3::Zero();
    Vec3 m_acc = Vec3::Zero();

    ImuSample();
    ImuSample(double t, const Vec3 &gyro, const Vec3 &acc);

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const ImuSample &s);

}  // namespace vins

#endif  // __VINS_TYPES_IMU_SAMPLE_H__
