#ifndef __VINS_MODULE_GEOMETRY_TRIANGULATION_H__
#define __VINS_MODULE_GEOMETRY_TRIANGULATION_H__

// 三角化（线性最小二乘，纯 Eigen）
//   - triangulateStereo: 已知左右相机相对位姿，用两目归一化坐标求 3D 点（cam0 系）
//   - triangulateTwoView: 已知两帧相机世界位姿，用两帧归一化坐标求 3D 点（世界系）

#include "types/point3d.h"
#include "types/pose3d.h"

namespace vins {

// 双目三角化：
//   T_cam0_cam1: 把 cam1 系点变到 cam0 系（P_cam0 = R * P_cam1 + t）
//   norm0/norm1: 归一化平面坐标 (x/z, y/z)
//   成功返回 true，P_cam0 为 cam0 系下 3D 点（要求两相机系深度 > 0）
bool triangulateStereo(const Pose3D &T_cam0_cam1,
                       const Vec2 &norm0, const Vec2 &norm1,
                       Vec3 &P_cam0);

// 双视图三角化（世界系）：
//   T_w_c0/T_w_c1: 两帧相机在世界系中的位姿
//   成功返回 true，P_world 为世界系 3D 点（要求两帧相机系深度 > 0）
bool triangulateTwoView(const Pose3D &T_w_c0, const Pose3D &T_w_c1,
                        const Vec2 &norm0, const Vec2 &norm1,
                        Point3D &P_world);

}  // namespace vins

#endif  // __VINS_MODULE_GEOMETRY_TRIANGULATION_H__
