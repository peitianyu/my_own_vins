#ifndef __VINS_TYPES_ROTATION_H__
#define __VINS_TYPES_ROTATION_H__

// SO(3) 基础工具：旋转向量 <-> 四元数、反对称矩阵、右扰动增量
// 约定：旋转向量 theta 为 body 系下的旋转；q' = q * exp(theta)

#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

namespace vins {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

// 反对称矩阵：[v]_x，满足 [v]_x * w == v × w
Mat3 skewSymmetric(const Vec3 &v);

// 旋转向量 -> 四元数（Rodrigues）
Eigen::Quaterniond expmap(const Vec3 &theta);

// 四元数 -> 旋转向量（角度取 [0, pi]）
Vec3 logmap(const Eigen::Quaterniond &q_in);

// VINS 约定：deltaQ(theta) 用于 q' = q * deltaQ(theta)
Eigen::Quaterniond deltaQ(const Vec3 &theta);

// 四元数 -> yaw/pitch/roll（VINS 的 R2ypr 约定：R = Rz(yaw) * Ry(pitch) * Rx(roll)）
Vec3 quaternionToYpr(const Eigen::Quaterniond &q);

// yaw/pitch/roll -> 四元数（R = Rz(yaw) * Ry(pitch) * Rx(roll)）
Eigen::Quaterniond yprToQuaternion(double yaw, double pitch, double roll);

// 规范四元数符号（w < 0 时翻转）
Eigen::Quaterniond positify(const Eigen::Quaterniond &q);

// 四元数左乘/右乘矩阵（4x4）
Eigen::Matrix4d Qleft(const Eigen::Quaterniond &q);
Eigen::Matrix4d Qright(const Eigen::Quaterniond &q);

// 四元数乘法对应矩阵：q1 ⊗ q2 = Qleft(q1) * q2 的向量形式
Eigen::Quaterniond quatMultiply(const Eigen::Quaterniond &q1, const Eigen::Quaterniond &q2);

// 重力对齐：把测量加速度向量 g 旋到 +z 方向，并把 yaw 归零（VINS 的 g2R）
Mat3 gravityToRotation(const Vec3 &g);

}  // namespace vins

#endif  // __VINS_TYPES_ROTATION_H__
