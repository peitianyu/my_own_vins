#ifndef __VINS_TYPES_POSE3D_H__
#define __VINS_TYPES_POSE3D_H__

// 3D 位姿：T_w_b（body -> world）
//   p_world = R_w_b * p_body + t_w_b
// 优化用右扰动 [dp(3); dtheta(3)]：
//   p' = p + dp
//   q' = q * deltaQ(dtheta)   （dtheta 为 body 系小转角）

#include <iostream>
#include <string>

#include "types/point3d.h"
#include "types/rotation.h"

namespace vins {

struct Pose3D {
    Eigen::Quaterniond m_q = Eigen::Quaterniond::Identity();  // R_w_b
    Point3D m_p = Point3D();                                  // t_w_b（world 系下 body 原点位置）

    Pose3D();
    Pose3D(const Eigen::Quaterniond &q, const Point3D &p);
    Pose3D(const Mat3 &R, const Point3D &p);
    explicit Pose3D(const Point3D &p);

    static Pose3D Identity();

    const Eigen::Quaterniond &q() const;
    const Point3D &p() const;
    const Vec3 &t() const;
    Mat3 R() const;

    Pose3D inverse() const;

    Pose3D operator*(const Pose3D &rhs) const;  // T1 * T2
    Point3D operator*(const Point3D &rhs) const; // T * p

    bool operator==(const Pose3D &o) const;
    bool operator!=(const Pose3D &o) const;

    // 流形上的加法/减法（优化用）：delta = [dp; dtheta]
    Pose3D boxPlus(const Eigen::Matrix<double, 6, 1> &delta) const;
    Eigen::Matrix<double, 6, 1> boxMinus(const Pose3D &other) const;

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const Pose3D &pose);

struct TimedPose3D {
    double m_time_stamp = 0.0;
    Pose3D m_pose;

    TimedPose3D();
    TimedPose3D(double t, const Pose3D &pose);

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const TimedPose3D &tp);

}  // namespace vins

#endif  // __VINS_TYPES_POSE3D_H__
