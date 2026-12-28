#ifndef __VINS_TYPES_ODOMETRY_H__
#define __VINS_TYPES_ODOMETRY_H__

// VIO 输出（对外）：时间戳 + 位姿 + 速度 + 有效性
// （替代之前 ros 发布路径里的 std_msgs::Header + nav_msgs::Odometry）

#include <iostream>
#include <string>

#include "types/pose3d.h"

namespace vins {

struct Odometry {
    double m_time_stamp = 0.0;
    Pose3D m_pose;                       // T_w_b
    Vec3 m_velocity = Vec3::Zero();      // world 系速度
    bool m_valid = false;                // 估计器完成初始化后才为 true

    Odometry();

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const Odometry &odom);

}  // namespace vins

#endif  // __VINS_TYPES_ODOMETRY_H__
