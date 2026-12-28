#include "types/speed_bias.h"

#include <iomanip>
#include <sstream>

namespace vins {

SpeedBias::SpeedBias() = default;

SpeedBias::SpeedBias(const Vec3 &v, const Vec3 &ba, const Vec3 &bg)
    : m_v(v), m_ba(ba), m_bg(bg) {}

void SpeedBias::boxPlus(const Eigen::Matrix<double, 9, 1> &delta)
{
    m_v += delta.segment<3>(0);
    m_ba += delta.segment<3>(3);
    m_bg += delta.segment<3>(6);
}

Eigen::Matrix<double, 9, 1> SpeedBias::boxMinus(const SpeedBias &other) const
{
    Eigen::Matrix<double, 9, 1> d;
    d.segment<3>(0) = m_v - other.m_v;
    d.segment<3>(3) = m_ba - other.m_ba;
    d.segment<3>(6) = m_bg - other.m_bg;
    return d;
}

std::string SpeedBias::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "v: " << m_v.transpose() << " ba: " << m_ba.transpose() << " bg: " << m_bg.transpose();
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const SpeedBias &sb)
{
    os << sb.ToStr();
    return os;
}

}  // namespace vins
