#include "types/pose3d.h"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace vins {

Pose3D::Pose3D() = default;

Pose3D::Pose3D(const Eigen::Quaterniond &q, const Point3D &p)
    : m_q(q.normalized()), m_p(p) {}

Pose3D::Pose3D(const Mat3 &R, const Point3D &p)
    : m_q(Eigen::Quaterniond(R).normalized()), m_p(p) {}

Pose3D::Pose3D(const Point3D &p)
    : m_q(Eigen::Quaterniond::Identity()), m_p(p) {}

Pose3D Pose3D::Identity()
{
    return Pose3D();
}

const Eigen::Quaterniond &Pose3D::q() const { return m_q; }
const Point3D &Pose3D::p() const { return m_p; }
const Vec3 &Pose3D::t() const { return m_p.m_pt; }
Mat3 Pose3D::R() const { return m_q.toRotationMatrix(); }

Pose3D Pose3D::inverse() const
{
    const Eigen::Quaterniond qi = m_q.conjugate();
    const Vec3 ti = -(qi.toRotationMatrix() * m_p.m_pt);
    return Pose3D(qi, Point3D(ti));
}

Pose3D Pose3D::operator*(const Pose3D &rhs) const
{
    return Pose3D(m_q * rhs.m_q, Point3D(m_q * rhs.m_p.m_pt + m_p.m_pt));
}

Point3D Pose3D::operator*(const Point3D &rhs) const
{
    return Point3D(m_q * rhs.m_pt + m_p.m_pt);
}

bool Pose3D::operator==(const Pose3D &o) const
{
    return (m_p - o.m_p).norm() < 1e-9 &&
           std::abs(std::abs(m_q.dot(o.m_q)) - 1.0) < 1e-9;
}

bool Pose3D::operator!=(const Pose3D &o) const
{
    return !(*this == o);
}

Pose3D Pose3D::boxPlus(const Eigen::Matrix<double, 6, 1> &delta) const
{
    Pose3D out;
    out.m_p = Point3D(m_p.m_pt + delta.head<3>());
    out.m_q = (m_q * deltaQ(Vec3(delta.tail<3>()))).normalized();
    return out;
}

Eigen::Matrix<double, 6, 1> Pose3D::boxMinus(const Pose3D &other) const
{
    Eigen::Matrix<double, 6, 1> d;
    d.head<3>() = m_p.m_pt - other.m_p.m_pt;
    d.tail<3>() = logmap(other.m_q.conjugate() * m_q);
    return d;
}

std::string Pose3D::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "p: " << m_p.ToStr()
        << " q(wxyz): " << m_q.w() << " " << m_q.x() << " " << m_q.y() << " " << m_q.z();
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const Pose3D &pose)
{
    os << pose.ToStr();
    return os;
}

TimedPose3D::TimedPose3D() = default;

TimedPose3D::TimedPose3D(double t, const Pose3D &pose)
    : m_time_stamp(t), m_pose(pose) {}

std::string TimedPose3D::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6) << m_time_stamp << " " << m_pose.ToStr();
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const TimedPose3D &tp)
{
    os << tp.ToStr();
    return os;
}

}  // namespace vins
