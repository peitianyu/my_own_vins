#ifndef __VINS_TYPES_KEYFRAME_H__
#define __VINS_TYPES_KEYFRAME_H__

// 关键帧（后端位姿图 / 回环 / 子图用）
// VIO 滑窗里的普通帧不建 KeyFrame，只在关键帧判定通过时生成

#include <iostream>
#include <string>

#include "types/pose3d.h"

namespace vins {

struct KeyFrame {
    int m_id = -1;                      // 全局关键帧编号
    double m_time_stamp = 0.0;
    Pose3D m_vio_pose;                  // VIO 原始位姿（回环修正前）
    Pose3D m_pose;                      // 位姿图修正后的位姿
    Vec3 m_velocity = Vec3::Zero();
    Vec3 m_ba = Vec3::Zero();
    Vec3 m_bg = Vec3::Zero();
    bool m_has_loop = false;            // 是否检测到回环
    int m_loop_id = -1;                 // 回环目标关键帧 id
    Pose3D m_loop_relative;             // 回环相对位姿（cur <- loop）

    KeyFrame();

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const KeyFrame &kf);

}  // namespace vins

#endif  // __VINS_TYPES_KEYFRAME_H__
