#include "module/estimator/feature_manager.h"

#include "module/geometry/triangulation.h"

namespace vins {

void FeatureManager::reset()
{
    m_tracks.clear();
}

void FeatureManager::addFrameFeatures(int frame_idx, const FrameFeatures &feats)
{
    for (const auto &ff : feats)
    {
        auto it = m_tracks.find(ff.m_id);
        if (it == m_tracks.end())
        {
            FeatureTrack tr;
            tr.m_id = ff.m_id;
            tr.m_start_frame = frame_idx;
            tr.m_obs.push_back(ff.m_obs);
            m_tracks.emplace(ff.m_id, std::move(tr));
        }
        else
        {
            FeatureTrack &tr = it->second;
            // 观测必须连续（tracker 的 id 一旦丢失不会再出现）
            if (tr.endFrame() == frame_idx - 1)
            {
                tr.m_obs.push_back(ff.m_obs);
            }
        }
    }
}

void FeatureManager::triangulate(int frame_count, const Pose3D *pose_wb,
                                 const Pose3D &T_b_c0, const Pose3D &T_b_c1)
{
    // cam1 在 cam0 系下的相对位姿：T_c0_c1 = T_b_c0^{-1} * T_b_c1
    const Pose3D T_c0_c1 = T_b_c0.inverse() * T_b_c1;
    const Pose3D T_c0_b = T_b_c0.inverse();

    for (auto &kv : m_tracks)
    {
        FeatureTrack &tr = kv.second;
        if (tr.m_inv_depth > 0.0 || tr.m_obs.empty())
        {
            continue;
        }
        if (tr.m_start_frame < 0 || tr.m_start_frame >= frame_count)
        {
            continue;
        }
        const FeatureObs &obs0 = tr.m_obs[0];

        if (obs0.m_has_right)
        {
            // 双目三角化（点在 cam0 系）
            Vec3 P_cam0;
            if (triangulateStereo(T_c0_c1, obs0.m_norm, obs0.m_norm_right, P_cam0) &&
                P_cam0.z() > 1e-3)
            {
                tr.m_inv_depth = 1.0 / P_cam0.z();
            }
            continue;
        }
        if (tr.m_obs.size() >= 2)
        {
            // 两视图三角化（世界系）
            const int i = tr.m_start_frame;
            const int j = i + 1;
            if (j >= frame_count) continue;
            const Pose3D T_w_c0_i = pose_wb[i] * T_b_c0;
            const Pose3D T_w_c0_j = pose_wb[j] * T_b_c0;
            Point3D P_w;
            if (triangulateTwoView(T_w_c0_i, T_w_c0_j, obs0.m_norm, tr.m_obs[1].m_norm, P_w))
            {
                const Point3D P_b = pose_wb[i].inverse() * P_w;
                const Vec3 P_c = T_c0_b.R() * P_b.vec() + T_c0_b.t();
                if (P_c.z() > 1e-3)
                {
                    tr.m_inv_depth = 1.0 / P_c.z();
                }
            }
        }
    }
}

void FeatureManager::prune(int min_obs)
{
    for (auto it = m_tracks.begin(); it != m_tracks.end();)
    {
        FeatureTrack &tr = it->second;
        if (tr.m_obs.empty())
        {
            it = m_tracks.erase(it);
            continue;
        }
        const bool stereo_single = (tr.m_obs.size() == 1 && tr.m_obs[0].m_has_right);
        if (tr.m_inv_depth > 0.0)
        {
            // 已三角化：观测太少且非右目单观测 → 丢弃
            if (static_cast<int>(tr.m_obs.size()) < min_obs && !stereo_single)
            {
                it = m_tracks.erase(it);
                continue;
            }
        }
        else
        {
            // 未三角化：留 1 个观测等下一帧两视图三角化；>=2 个观测仍失败 → 丢弃
            if (tr.m_obs.size() >= 2)
            {
                it = m_tracks.erase(it);
                continue;
            }
        }
        tr.m_used_num = static_cast<int>(tr.m_obs.size());
        ++it;
    }
}

void FeatureManager::dropFrame0(const Pose3D &T_w_c0_old_host, const Pose3D &T_w_c0_new_host)
{
    for (auto it = m_tracks.begin(); it != m_tracks.end();)
    {
        FeatureTrack &tr = it->second;
        if (tr.m_start_frame == 0)
        {
            // 主机位帧被丢弃：若已有逆深度，先把它重新参数化到新主机位相机系
            if (tr.m_inv_depth > 0.0 && !tr.m_obs.empty())
            {
                const Vec3 host_h(tr.m_obs[0].m_norm.x(), tr.m_obs[0].m_norm.y(), 1.0);
                const Vec3 P_c_old = host_h / tr.m_inv_depth;
                const Vec3 P_w = T_w_c0_old_host.R() * P_c_old + T_w_c0_old_host.t();
                const Vec3 P_c_new = T_w_c0_new_host.R().transpose() * (P_w - T_w_c0_new_host.t());
                if (P_c_new.z() > 1e-3)
                {
                    tr.m_inv_depth = 1.0 / P_c_new.z();
                }
                else
                {
                    tr.m_inv_depth = -1.0;  // 新主机位看不到 -> 交给 prune/triangulate
                }
            }
            if (!tr.m_obs.empty())
            {
                tr.m_obs.erase(tr.m_obs.begin());
            }
            // start_frame 保持 0（原来的槽位 1 变成新的槽位 0）
        }
        else
        {
            tr.m_start_frame -= 1;
        }
        if (tr.m_obs.empty())
        {
            it = m_tracks.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

int FeatureManager::observationCount() const
{
    int n = 0;
    for (const auto &kv : m_tracks)
    {
        n += static_cast<int>(kv.second.m_obs.size());
    }
    return n;
}


void FeatureManager::removeSecondNew(int new_frame_slot,
                                     const Pose3D &T_w_c0_old_host,
                                     const Pose3D &T_w_c0_new_host)
{
    const int drop_slot = new_frame_slot - 1;
    for (auto it = m_tracks.begin(); it != m_tracks.end();)
    {
        FeatureTrack &tr = it->second;
        if (tr.m_start_frame == new_frame_slot)
        {
            // 仅当前最新帧出现的新特征：随最新帧搬到 drop_slot
            tr.m_start_frame = drop_slot;
            ++it;
            continue;
        }
        const int end = tr.endFrame();
        if (end < drop_slot)
        {
            ++it;
            continue;
        }
        const bool host_dropped = (tr.m_start_frame == drop_slot);
        if (host_dropped && tr.m_inv_depth > 0.0 && !tr.m_obs.empty())
        {
            // host 帧就是被删的次新帧：把逆深度从旧 host 相机系重参数化到新 host（原最新帧）
            const Vec3 host_h(tr.m_obs[0].m_norm.x(), tr.m_obs[0].m_norm.y(), 1.0);
            const Vec3 P_c_old = host_h / tr.m_inv_depth;
            const Vec3 P_w = T_w_c0_old_host.R() * P_c_old + T_w_c0_old_host.t();
            const Vec3 P_c_new = T_w_c0_new_host.R().transpose() * (P_w - T_w_c0_new_host.t());
            if (P_c_new.z() > 1e-3)
            {
                tr.m_inv_depth = 1.0 / P_c_new.z();
            }
            else
            {
                tr.m_inv_depth = -1.0;
            }
        }
        const int j = drop_slot - tr.m_start_frame;
        if (j >= 0 && j < static_cast<int>(tr.m_obs.size()))
        {
            tr.m_obs.erase(tr.m_obs.begin() + j);
        }
        if (tr.m_obs.empty())
        {
            it = m_tracks.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

}  // namespace vins
