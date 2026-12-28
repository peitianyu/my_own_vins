#ifndef __VINS_MODULE_ESTIMATOR_FEATURE_MANAGER_H__
#define __VINS_MODULE_ESTIMATOR_FEATURE_MANAGER_H__

// 滑窗内的特征轨迹管理（FeatureTrack 集合）：
//   - addFrameFeatures: 按特征 id 累积观测（每个 id 的观测在时间上连续）
//   - triangulate: 为尚无逆深度的特征做三角化（双目优先，其次两视图）
//   - dropFrame: 滑窗左移时删除槽位 0 的观测并平移帧索引

#include <map>
#include <vector>

#include "types/feature.h"
#include "types/pose3d.h"

namespace vins {

class FeatureManager {
  public:
    FeatureManager() = default;

    void reset();

    // 追加一帧观测：frame_idx 为窗口槽位索引；新特征 start_frame = frame_idx
    void addFrameFeatures(int frame_idx, const FrameFeatures &feats);

    // 为尚无极深度的特征做三角化
    //   pose_wb[i]: 槽位 i 的 body 位姿 T_w_b
    //   T_b_c0 / T_b_c1: cam -> body 外参
    void triangulate(int frame_count, const Pose3D *pose_wb,
                     const Pose3D &T_b_c0, const Pose3D &T_b_c1);

    // 删除无效 / 观测太少的特征
    void prune(int min_obs = 2);

    // 滑窗左移：丢弃槽位 0 的帧（start_frame==0 的轨迹去掉第一个观测，其余 start_frame--）
    // T_w_c0_old_host / T_w_c0_new_host: 旧槽位 0 与新槽位 0（原槽位 1）的 cam0 相机位姿，
    // 用于对 start_frame==0 的特征把逆深度重新参数化到新主机位相机系
    void dropFrame0(const Pose3D &T_w_c0_old_host, const Pose3D &T_w_c0_new_host);

    // 次新帧滑窗（MARGIN_SECOND_NEW）：丢弃槽位 new_frame_slot-1 的次新帧，
    // 最新帧 new_frame_slot 搬到 new_frame_slot-1；删除各特征在该次新帧的观测并平移帧索引。
    // T_w_c0_old_host/new_host: 被删次新帧与最新帧的 cam0 相机位姿（host 被删时重参数化逆深度）
    void removeSecondNew(int new_frame_slot,
                         const Pose3D &T_w_c0_old_host,
                         const Pose3D &T_w_c0_new_host);

    std::map<int, FeatureTrack> &tracks() { return m_tracks; }
    const std::map<int, FeatureTrack> &tracks() const { return m_tracks; }

    int featureCount() const { return static_cast<int>(m_tracks.size()); }
    int observationCount() const;

  private:
    std::map<int, FeatureTrack> m_tracks;
};

}  // namespace vins

#endif  // __VINS_MODULE_ESTIMATOR_FEATURE_MANAGER_H__
