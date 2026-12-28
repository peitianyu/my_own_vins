#include "types/imu_sample.h"

#include <iomanip>
#include <sstream>

namespace vins {

ImuSample::ImuSample() = default;

ImuSample::ImuSample(double t, const Vec3 &gyro, const Vec3 &acc)
    : m_time_stamp(t), m_gyro(gyro), m_acc(acc) {}

std::string ImuSample::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6) << m_time_stamp
        << " gyro: " << std::setprecision(4) << m_gyro.transpose()
        << " acc: " << m_acc.transpose();
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const ImuSample &s)
{
    os << s.ToStr();
    return os;
}

}  // namespace vins
