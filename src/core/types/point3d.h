#ifndef __VINS_TYPES_POINT3D_H__
#define __VINS_TYPES_POINT3D_H__

// 3D 点（Eigen::Vector3d 的轻量封装，便于日志/序列化/与 Eigen 互操作）

#include <iostream>
#include <string>

#include "types/rotation.h"

namespace vins {

struct Point3D {
    Vec3 m_pt = Vec3::Zero();

    Point3D();
    explicit Point3D(const Vec3 &p);
    Point3D(double x, double y, double z);

    double x() const;
    double y() const;
    double z() const;

    const Vec3 &vec() const;
    Vec3 &vec();
    operator const Vec3 &() const;  // 方便直接当 Eigen 向量用

    double norm() const;
    double squaredNorm() const;
    Point3D normalized() const;

    Point3D operator+(const Point3D &o) const;
    Point3D operator-(const Point3D &o) const;
    Point3D operator-() const;
    Point3D operator*(double s) const;
    Point3D operator/(double s) const;

    Point3D &operator+=(const Point3D &o);
    Point3D &operator-=(const Point3D &o);

    bool operator==(const Point3D &o) const;
    bool operator!=(const Point3D &o) const;

    double dot(const Point3D &o) const;
    Point3D cross(const Point3D &o) const;

    std::string ToStr() const;
};

Point3D operator*(double s, const Point3D &p);
std::ostream &operator<<(std::ostream &os, const Point3D &p);

}  // namespace vins

#endif  // __VINS_TYPES_POINT3D_H__
