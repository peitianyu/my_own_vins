#ifndef __VINS_MODULE_FEATURE_TRACKER_FEATURE_TRACKER_H__
#define __VINS_MODULE_FEATURE_TRACKER_FEATURE_TRACKER_H__

// 前端特征跟踪（纯 Eigen 实现，不依赖 OpenCV）：
//   1) 金字塔 LK 光流跟踪上一帧特征（可带反向光流校验）
//   2) 角点检测补充新特征（Shi-Tomasi + 最小间距掩膜，避开已有特征）
//   3) 用相机模型把像素去畸变到归一化平面，按帧间时间差算归一化平面速度
//   4) 双相机：左目特征在右目图上做 LK + 反向校验，填 m_has_right / uv_right / norm_right
//   5) 输出带 id 的 FrameFeatures，供 estimator 使用

#include <map>
#include <memory>
#include <vector>

#include "module/camera/camera_model.h"
#include "module/feature_tracker/corner_detector.h"
#include "module/feature_tracker/optical_flow.h"
#include "types/feature.h"
#include "types/image.h"

namespace vins {

struct FeatureTrackerConfig {
    int m_max_cnt = 150;          // 每帧最大特征数
    double m_min_dist = 30.0;     // 特征间最小像素距离
    double m_quality = 0.01;      // 角点质量阈值（相对最大响应）
    int m_block_size = 3;         // 角点结构张量窗口
    int m_border = 8;             // 角点检测边界安全距离
    int m_lk_levels = 3;          // LK 金字塔层数
    int m_lk_win = 21;            // LK 窗口大小
    int m_lk_max_iter = 30;       // LK 单层最大迭代次数
    bool m_flow_back = true;      // 反向光流校验
    double m_fb_thresh = 0.5;     // 反向光流回差阈值（像素）
};

// 每帧跟踪统计（诊断用）
struct TrackerStats {
    int m_input_pts = 0;    // 上一帧带入特征数
    int m_tracked_ok = 0;   // 左目跟踪 + 边界/反向校验通过数
    int m_left_reject = 0;  // 左目被剔除数
    int m_new_pts = 0;      // 新检测角点数
    int m_out = 0;          // 输出左目特征数
    int m_right_ok = 0;     // 右目匹配成功数
    int m_right_reject = 0; // 右目匹配失败数
};

class FeatureTracker {
  public:
    // 单目
    explicit FeatureTracker(const CameraModel *camera0,
                            const FeatureTrackerConfig &cfg = FeatureTrackerConfig());
    // 双目（camera1 为右目相机模型）
    FeatureTracker(const CameraModel *camera0, const CameraModel *camera1,
                   const FeatureTrackerConfig &cfg = FeatureTrackerConfig());

    // 单目：跟踪一帧
    FrameFeatures track(const Image &img0, double time_stamp);
    // 双目：跟踪一帧并做右目匹配
    FrameFeatures trackStereo(const Image &img0, const Image &img1, double time_stamp);

    // 清空状态（下一帧重新开始）
    void reset();

    void setCamera(const CameraModel *camera0) { m_camera = camera0; }
    void setCameraRight(const CameraModel *camera1) { m_camera1 = camera1; }
    const FeatureTrackerConfig &config() const { return m_cfg; }
    int nextFeatureId() const { return m_next_id; }
    const Image &prevImage() const { return m_prev_img; }
    const TrackerStats &lastStats() const { return m_stats; }

  private:
    FrameFeatures trackImpl(const Image &img0, const Image *img1, double time_stamp);

    const CameraModel *m_camera = nullptr;
    const CameraModel *m_camera1 = nullptr;
    FeatureTrackerConfig m_cfg;
    std::unique_ptr<CornerDetector> m_detector;  // 复用角点检测器及其工作缓冲区
    TrackerStats m_stats;

    Image m_prev_img;
    ImagePyramid m_prev_pyr;                // 上一帧左目图像金字塔（缓存复用）
    ImagePyramid m_cur_pyr;                 // 当前帧左目金字塔（与 m_prev_pyr 双缓冲交换）
    ImagePyramid m_right_pyr;               // 当前帧右目金字塔（缓存复用）
    double m_prev_time = -1.0;
    std::vector<Vec2> m_prev_pts;
    std::vector<int> m_prev_ids;
    std::vector<int> m_prev_track_cnt;
    std::map<int, Vec2> m_prev_norm;        // 上一帧左目归一化坐标（按特征 id）
    std::map<int, Vec2> m_prev_norm_right;  // 上一帧右目归一化坐标（按特征 id）
    std::map<int, Vec2> m_prev_disp;        // 上一帧左右目像素视差 uv_right - uv（右目跟踪初值）
    int m_next_id = 0;
};

}  // namespace vins

#endif  // __VINS_MODULE_FEATURE_TRACKER_FEATURE_TRACKER_H__
