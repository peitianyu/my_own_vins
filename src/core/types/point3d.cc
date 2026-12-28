#include "types/point3d.h"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace vins {

Point3D::Point3D() = default;

Point3D::Point3D(const Vec3 &p) : m_pt(p) {}

Point3D::Point3D(double x, double y, double z) : m_pt(x, y, z) {}

double Point3D::x() const { return m_pt.x(); }
double Point3D::y() const { return m_pt.y(); }
double Point3D::z() const { return m_pt.z(); }

const Vec3 &Point3D::vec() const { return m_pt; }
Vec3 &Point3D::vec() { return m_pt; }

Point3D::operator const Vec3 &() const { return m_pt; }

double Point3D::norm() const { return m_pt.norm(); }
double Point3D::squaredNorm() const { return m_pt.squaredNorm(); }

Point3D Point3D::normalized() const { return Point3D(m_pt.normalized()); }

Point3D Point3D::operator+(const Point3D &o) const { return Point3D(m_pt + o.m_pt); }
Point3D Point3D::operator-(const Point3D &o) const { return Point3D(m_pt - o.m_pt); }
Point3D Point3D::operator-() const { return Point3D(-m_pt); }
Point3D Point3D::operator*(double s) const { return Point3D(m_pt * s); }
Point3D Point3D::operator/(double s) const { return Point3D(m_pt / s); }

Point3D &Point3D::operator+=(const Point3D &o) { m_pt += o.m_pt; return *this; }
Point3D &Point3D::operator-=(const Point3D &o) { m_pt -= o.m_pt; return *this; }

bool Point3D::operator==(const Point3D &o) const { return (m_pt - o.m_pt).norm() < 1e-9; }
bool Point3D::operator!=(const Point3D &o) const { return !(*this == o); }

double Point3D::dot(const Point3D &o) const { return m_pt.dot(o.m_pt); }
Point3D Point3D::cross(const Point3D &o) const { return Point3D(m_pt.cross(o.m_pt)); }

std::string Point3D::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << m_pt.x() << " " << m_pt.y() << " " << m_pt.z();
    return oss.str();
}

Point3D operator*(double s, const Point3D &p) { return p * s; }

std::ostream &operator<<(std::ostream &os, const Point3D &p)
{
    os << p.ToStr();
    return os;
}

}  // namespace vins
