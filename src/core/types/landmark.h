#ifndef __VINS_TYPES_LANDMARK_H__
#define __VINS_TYPES_LANDMARK_H__

// 3D 路标点（三角化后的地图点）

#include <iostream>
#include <string>

#include "types/point3d.h"

namespace vins {

struct Landmark {
    int m_id = -1;
    Point3D m_pos;                     // 世界系 3D 位置
    int m_first_frame = -1;            // 首次观测帧索引（窗口内/全局）
    int m_obs_count = 0;               // 被观测次数
    bool m_valid = true;

    Landmark();

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const Landmark &lm);

}  // namespace vins

#endif  // __VINS_TYPES_LANDMARK_H__
