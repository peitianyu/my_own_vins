#ifndef __VINS_TYPES_FEATURE_H__
#define __VINS_TYPES_FEATURE_H__

// 特征观测与轨迹：
//   FeatureObs    : 单帧内一个特征的观测（左目必有；右目可选）
//   FrameFeature  : 一帧里的一个特征观测（带 id）
//   FeatureTrack  : 跨帧的同一特征（滑窗内），含逆深度估计

#include <iostream>
#include <string>
#include <vector>

#include "types/rotation.h"

namespace vins {

struct FeatureObs {
    Vec2 m_uv = Vec2::Zero();            // 左目像素坐标 (u, v)
    Vec2 m_norm = Vec2::Zero();          // 左目去畸变归一化平面坐标 (x/z, y/z)
    Vec2 m_vel = Vec2::Zero();           // 左目归一化平面速度 (1/s)
    bool m_has_right = false;            // 是否有右目观测
    Vec2 m_uv_right = Vec2::Zero();      // 右目像素坐标
    Vec2 m_norm_right = Vec2::Zero();    // 右目归一化平面坐标
    Vec2 m_vel_right = Vec2::Zero();     // 右目归一化平面速度 (1/s)
    double m_td = 0.0;                   // 该观测对应的相机-IMU 时间偏移

    FeatureObs();

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const FeatureObs &obs);

struct FrameFeature {
    int m_id = -1;        // 特征 id（跟踪器分配，帧间连续）
    FeatureObs m_obs;
};

using FrameFeatures = std::vector<FrameFeature>;

struct FeatureTrack {
    int m_id = -1;
    int m_start_frame = 0;                  // 首个观测在窗口内的帧索引
    std::vector<FeatureObs> m_obs;          // m_obs[k] 对应帧 m_start_frame + k
    double m_inv_depth = -1.0;              // 逆深度（首个观测帧相机系）；<0 未三角化
    int m_used_num = 0;
    bool m_valid = true;
    int m_marg_count = 0;  // 作为 start0 特征进入边缘化先验的次数

    FeatureTrack();

    int endFrame() const;
    bool empty() const;
    size_t size() const;
};

}  // namespace vins

#endif  // __VINS_TYPES_FEATURE_H__
