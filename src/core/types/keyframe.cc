#include "types/keyframe.h"

#include <iomanip>
#include <sstream>

namespace vins {

KeyFrame::KeyFrame() = default;

std::string KeyFrame::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6)
        << "id: " << m_id << " t: " << m_time_stamp
        << " " << m_pose.ToStr();
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const KeyFrame &kf)
{
    os << kf.ToStr();
    return os;
}

}  // namespace vins
