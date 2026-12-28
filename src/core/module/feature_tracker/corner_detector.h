#ifndef __VINS_MODULE_FEATURE_TRACKER_CORNER_DETECTOR_H__
#define __VINS_MODULE_FEATURE_TRACKER_CORNER_DETECTOR_H__

// 角点检测（Shi-Tomasi 最小特征值 + 非极大值 + 最小间距掩膜，纯 Eigen/标准库实现，替代 goodFeaturesToTrack）

#include <vector>

#include "types/image.h"
#include "types/rotation.h"

namespace vins {

struct CornerDetectorParam {
    int m_max_corners = 150;    // 最多返回多少个角点
    double m_quality = 0.01;    // 最小特征值阈值 = quality * 最大特征值
    double m_min_dist = 30.0;   // 角点之间 / 与已有特征的最小像素距离
    int m_block_size = 3;       // 结构张量窗口大小（奇数）
    int m_border = 8;           // 图像边界安全边距
};

class CornerDetector {
  public:
    explicit CornerDetector(const CornerDetectorParam &param = CornerDetectorParam());

    // 在 img 中检测角点；existing 为已有特征位置，会按 min_dist 避让
    std::vector<Vec2> detect(const Image &img, const std::vector<Vec2> &existing = {}) const;

    const CornerDetectorParam &param() const { return m_param; }
    void setMaxCorners(int n) { m_param.m_max_corners = n; }

  private:
    CornerDetectorParam m_param;
    // 复用的工作缓冲区（避免每帧重新分配/清零）
    mutable std::vector<float> m_gx, m_gy, m_hxx, m_hxy, m_hyy, m_resp;
    mutable std::vector<unsigned char> m_mask;
};

}  // namespace vins

#endif  // __VINS_MODULE_FEATURE_TRACKER_CORNER_DETECTOR_H__
