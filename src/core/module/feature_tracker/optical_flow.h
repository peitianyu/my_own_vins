#ifndef __VINS_MODULE_FEATURE_TRACKER_OPTICAL_FLOW_H__
#define __VINS_MODULE_FEATURE_TRACKER_OPTICAL_FLOW_H__

// 金字塔 LK 光流（纯 Eigen + 标准库实现，不依赖 OpenCV）
//   - 图像金字塔：2x2 均值下采样，坐标按像素中心映射：
//       toLevel:   u_l = (u + 0.5) / 2^l - 0.5
//   - 单点：粗到细逐层 LK 迭代（模板梯度预计算 + A 矩阵固定，每轮只采样 cur 一次）
//   - ImagePyramid 可预先构建复用（同一帧的左右目 / FB 校验共享）

#include <vector>

#include "types/image.h"
#include "types/rotation.h"

namespace vins {

struct LkParam {
    int m_levels = 3;      // 金字塔层数（1 = 仅在原图）
    int m_win = 21;        // 窗口大小（奇数，最大 31）
    int m_max_iter = 15;   // 单层最大迭代次数
};

struct PyrLevel {
    int w = 0;
    int h = 0;
    std::vector<float> img;  // 灰度
    std::vector<float> gx;   // dI/dx
    std::vector<float> gy;   // dI/dy
};

class ImagePyramid {
  public:
    void build(const Image &img, int levels);
    bool empty() const { return m_levels.empty(); }
    int levels() const { return static_cast<int>(m_levels.size()); }
    const std::vector<PyrLevel> &data() const { return m_levels; }

  private:
    std::vector<PyrLevel> m_levels;
};

// 使用预构建金字塔批量跟踪
//   init_pts: 可选初值（与 prev_pts 等长；为空时用 prev_pts 自身作为初值）
void trackPoints(const ImagePyramid &prev_pyr, const ImagePyramid &cur_pyr,
                 const std::vector<Vec2> &prev_pts,
                 std::vector<Vec2> &cur_pts,
                 std::vector<uchar> &status,
                 const LkParam &param = LkParam(),
                 const std::vector<Vec2> *init_pts = nullptr);

// 便捷版：内部构建金字塔（比复用慢，注意单帧内不要重复调用）
void trackPoints(const Image &prev, const Image &cur,
                 const std::vector<Vec2> &prev_pts,
                 std::vector<Vec2> &cur_pts,
                 std::vector<uchar> &status,
                 const LkParam &param = LkParam(),
                 const std::vector<Vec2> *init_pts = nullptr);

}  // namespace vins

#endif  // __VINS_MODULE_FEATURE_TRACKER_OPTICAL_FLOW_H__
