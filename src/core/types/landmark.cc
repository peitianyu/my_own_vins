#include "types/landmark.h"

#include <iomanip>
#include <sstream>

namespace vins {

Landmark::Landmark() = default;

std::string Landmark::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "id: " << m_id << " pos: " << m_pos.ToStr()
        << " first: " << m_first_frame << " obs: " << m_obs_count;
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const Landmark &lm)
{
    os << lm.ToStr();
    return os;
}

}  // namespace vins
