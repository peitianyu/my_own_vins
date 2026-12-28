#ifndef __VINS_TEST_SYNTH_H__
#define __VINS_TEST_SYNTH_H__

// 测试用合成图像生成（高斯斑点图，边缘平滑，适合 LK 光流 / 角点检测测试）

#include <algorithm>
#include <cmath>
#include <vector>

#include "types/image.h"
#include "types/rotation.h"

namespace synth {

inline vins::Image MakeBlobImage(int w, int h, const std::vector<vins::Vec2> &centers,
                                 double sigma = 4.0, double amp = 200.0, double offset = 20.0)
{
    vins::Image img(w, h);
    const double inv2s2 = 1.0 / (2.0 * sigma * sigma);
    for (int y = 0; y < h; ++y)
    {
        for (int x = 0; x < w; ++x)
        {
            double v = offset;
            for (const auto &c : centers)
            {
                const double dx = x - c.x();
                const double dy = y - c.y();
                v += amp * std::exp(-(dx * dx + dy * dy) * inv2s2);
            }
            v = std::max(0.0, std::min(255.0, v));
            img.at(x, y) = static_cast<vins::uchar>(std::lround(v));
        }
    }
    return img;
}

// 生成规则网格斑点
inline std::vector<vins::Vec2> GridCenters(int w, int h, int nx, int ny, double margin = 40.0)
{
    std::vector<vins::Vec2> centers;
    for (int j = 0; j < ny; ++j)
    {
        for (int i = 0; i < nx; ++i)
        {
            const double x = margin + (w - 2 * margin) * (nx > 1 ? static_cast<double>(i) / (nx - 1) : 0.5);
            const double y = margin + (h - 2 * margin) * (ny > 1 ? static_cast<double>(j) / (ny - 1) : 0.5);
            centers.push_back(vins::Vec2(x, y));
        }
    }
    return centers;
}

}  // namespace synth

#endif  // __VINS_TEST_SYNTH_H__
