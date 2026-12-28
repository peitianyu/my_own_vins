#include "types/odometry.h"

#include <iomanip>
#include <sstream>

namespace vins {

Odometry::Odometry() = default;

std::string Odometry::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6)
        << m_time_stamp << " " << m_pose.ToStr()
        << " v: " << std::setprecision(4) << m_velocity.transpose();
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const Odometry &odom)
{
    os << odom.ToStr();
    return os;
}

}  // namespace vins
