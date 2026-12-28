#ifndef __VINS_MODULE_GEOMETRY_PNP_H__
#define __VINS_MODULE_GEOMETRY_PNP_H__

// PnP（3D-2D 位姿求解）：
//   用世界系 3D 点 + 当前帧归一化平面观测（去畸变后的 x/z, y/z），从初值 T_wc 出发做 LM 精化。
//   等价于单位焦距的针孔重投影问题（复用 ReprojectionFactor + Optimizer）。
//   需要 >= 4 对点；初值需大致在真值附近（初始化里用上一帧位姿作初值）。

#include <vector>

#include "types/point3d.h"
#include "types/pose3d.h"

namespace vins {

bool solvePoseByPnp(const std::vector<Point3D> &pts_world,
                    const std::vector<Vec2> &pts_norm,
                    Pose3D &T_wc,
                    double max_mean_cost = 1e-4,
                    double *final_cost = nullptr);

}  // namespace vins

#endif  // __VINS_MODULE_GEOMETRY_PNP_H__
