#include "types/feature.h"

#include <iomanip>
#include <sstream>

namespace vins {

FeatureObs::FeatureObs() = default;

std::string FeatureObs::ToStr() const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "uv: " << m_uv.transpose()
        << " norm: " << std::setprecision(4) << m_norm.transpose()
        << " right: " << (m_has_right ? "yes" : "no");
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const FeatureObs &obs)
{
    os << obs.ToStr();
    return os;
}

FeatureTrack::FeatureTrack() = default;

int FeatureTrack::endFrame() const
{
    return m_start_frame + static_cast<int>(m_obs.size()) - 1;
}

bool FeatureTrack::empty() const
{
    return m_obs.empty();
}

size_t FeatureTrack::size() const
{
    return m_obs.size();
}

}  // namespace vins
