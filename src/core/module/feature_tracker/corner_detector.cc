#include "module/feature_tracker/corner_detector.h"

#include <algorithm>
#ifdef __AVX2__
#include <immintrin.h>
#endif
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <iostream>

namespace vins {

CornerDetector::CornerDetector(const CornerDetectorParam &param) : m_param(param) {}

std::vector<Vec2> CornerDetector::detect(const Image &img, const std::vector<Vec2> &existing) const
{
    const bool prof = (std::getenv("VINS_CORNER_PROF") != nullptr);
    auto nowc = []() { return std::chrono::steady_clock::now(); };
    auto msc = [](std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    const auto tc0 = nowc();

    std::vector<Vec2> corners;
    if (img.empty())
    {
        return corners;
    }
    const int w = img.m_width;
    const int h = img.m_height;
    const int border = std::max(m_param.m_border, m_param.m_block_size / 2 + 1);
    if (w <= 2 * border || h <= 2 * border)
    {
        return corners;
    }
    const size_t n = static_cast<size_t>(w) * h;

    // 复用工作缓冲区
    if (m_gx.size() != n)
    {
        m_gx.resize(n);
        m_gy.resize(n);
        m_hxx.resize(n);
        m_hxy.resize(n);
        m_hyy.resize(n);
        m_resp.resize(n);
        m_mask.resize(n);
    }
    std::vector<float> &gx = m_gx;
    std::vector<float> &gy = m_gy;
    std::vector<float> &hxx = m_hxx;
    std::vector<float> &hxy = m_hxy;
    std::vector<float> &hyy = m_hyy;
    std::vector<float> &resp = m_resp;
    std::vector<unsigned char> &mask = m_mask;

    // 1) 梯度 gx, gy（中心差分，float）：内点无分支便于向量化
    {
        const int w1 = w - 1;
        for (int y = 0; y < h; ++y)
        {
            const uchar *row = img.row(y);
            const uchar *row_u = img.row(y > 0 ? y - 1 : 0);
            const uchar *row_d = img.row(y + 1 < h ? y + 1 : h - 1);
            float *gxr = &gx[static_cast<size_t>(y) * w];
            float *gyr = &gy[static_cast<size_t>(y) * w];
            if (w > 1)
            {
                gxr[0] = static_cast<float>(row[1]) - static_cast<float>(row[0]);
                gxr[w1] = static_cast<float>(row[w1]) - static_cast<float>(row[w1 - 1]);
                int x = 1;
#ifdef __AVX2__
                const __m256 half = _mm256_set1_ps(0.5f);
                for (; x + 8 <= w1; x += 8)
                {
                    const __m128i l8 = _mm_loadl_epi64(reinterpret_cast<const __m128i *>(row + x - 1));
                    const __m128i r8 = _mm_loadl_epi64(reinterpret_cast<const __m128i *>(row + x + 1));
                    const __m256 fl = _mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(l8));
                    const __m256 fr = _mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(r8));
                    _mm256_storeu_ps(gxr + x, _mm256_mul_ps(half, _mm256_sub_ps(fr, fl)));
                }
#endif
                for (; x < w1; ++x)
                {
                    gxr[x] = 0.5f * (static_cast<float>(row[x + 1]) - static_cast<float>(row[x - 1]));
                }
            }
            else
            {
                gxr[0] = 0.f;
            }
            {
                int x = 0;
#ifdef __AVX2__
                const __m256 half = _mm256_set1_ps(0.5f);
                for (; x + 8 <= w; x += 8)
                {
                    const __m128i u8 = _mm_loadl_epi64(reinterpret_cast<const __m128i *>(row_u + x));
                    const __m128i d8 = _mm_loadl_epi64(reinterpret_cast<const __m128i *>(row_d + x));
                    const __m256 fu = _mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(u8));
                    const __m256 fd = _mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(d8));
                    _mm256_storeu_ps(gyr + x, _mm256_mul_ps(half, _mm256_sub_ps(fd, fu)));
                }
#endif
                for (; x < w; ++x)
                {
                    gyr[x] = 0.5f * (static_cast<float>(row_d[x]) - static_cast<float>(row_u[x]));
                }
            }
        }
    }
    const auto tc1 = nowc();

    // 2) 掩膜（已有特征 min_dist 半径内不检测）
    std::fill(mask.begin(), mask.end(), static_cast<unsigned char>(1));
    const int r_mask = static_cast<int>(std::ceil(m_param.m_min_dist));
    const int r_mask2 = r_mask * r_mask;
    for (const auto &e : existing)
    {
        const int ex = static_cast<int>(std::lround(e.x()));
        const int ey = static_cast<int>(std::lround(e.y()));
        const int x0 = std::max(0, ex - r_mask);
        const int x1 = std::min(w - 1, ex + r_mask);
        const int y0 = std::max(0, ey - r_mask);
        const int y1 = std::min(h - 1, ey + r_mask);
        for (int y = y0; y <= y1; ++y)
        {
            for (int x = x0; x <= x1; ++x)
            {
                const int dx = x - ex;
                const int dy = y - ey;
                if (dx * dx + dy * dy <= r_mask2)
                {
                    mask[static_cast<size_t>(y) * w + x] = 0;
                }
            }
        }
    }
    const auto tc2 = nowc();

    // 3) 结构张量：先按行求 box 和（3 个通道），再在 resp 循环里按列累加（可分盒式滤波，O(n) 且无大积分图）
    const int half = m_param.m_block_size / 2;
    const int bw = 2 * half + 1;
    // hxx/hxy/hyy 全量覆盖，无需清零
    for (int y = 0; y < h; ++y)
    {
        const float *gxr = &gx[static_cast<size_t>(y) * w];
        const float *gyr = &gy[static_cast<size_t>(y) * w];
        // 逐行滑动：先把窗口 [0..2*half] 的乘积和算出来，再逐像素滚动
        float rxx = 0.f, rxy = 0.f, ryy = 0.f;
        for (int x = 0; x < std::min(bw, w); ++x)
        {
            rxx += gxr[x] * gxr[x];
            rxy += gxr[x] * gyr[x];
            ryy += gyr[x] * gyr[x];
        }
        for (int x = 0; x < w; ++x)
        {
            const size_t idx = static_cast<size_t>(y) * w + x;
            const int x_out = x - half - 1;
            const int x_in = x + half;
            if (x > 0)
            {
                if (x_out >= 0)
                {
                    rxx -= gxr[x_out] * gxr[x_out];
                    rxy -= gxr[x_out] * gyr[x_out];
                    ryy -= gyr[x_out] * gyr[x_out];
                }
                if (x_in < w)
                {
                    rxx += gxr[x_in] * gxr[x_in];
                    rxy += gxr[x_in] * gyr[x_in];
                    ryy += gyr[x_in] * gyr[x_in];
                }
            }
            hxx[idx] = rxx;
            hxy[idx] = rxy;
            hyy[idx] = ryy;
        }
    }

    // 4) 按列累加得到结构张量 -> 最小特征值；被掩膜覆盖像素跳过
    std::fill(resp.begin(), resp.end(), 0.f);
    double max_resp = 0.0;
    for (int y = border; y < h - border; ++y)
    {
        for (int x = border; x < w - border; ++x)
        {
            const size_t idx = static_cast<size_t>(y) * w + x;
            if (mask[idx] == 0) continue;
            double xx = 0.0, xy = 0.0, yy = 0.0;
            for (int d = -half; d <= half; ++d)
            {
                const size_t j = idx + static_cast<size_t>(d) * w;
                xx += hxx[j];
                xy += hxy[j];
                yy += hyy[j];
            }
            const double tr = xx + yy;
            const double disc = std::sqrt(std::max(0.0, (xx - yy) * (xx - yy) + 4.0 * xy * xy));
            const double min_eig = 0.5 * (tr - disc);
            resp[idx] = static_cast<float>(min_eig);
            if (min_eig > max_resp) max_resp = min_eig;
        }
    }
    if (max_resp <= 1e-9)
    {
        return corners;
    }
    const auto tc4 = nowc();

    // 5) 3x3 非极大值抑制 + 按响应降序，贪心按 min_dist 选取（网格加速）
    const double thresh = m_param.m_quality * max_resp;
    struct Cand {
        float r;
        int x, y;
    };
    std::vector<Cand> cands;
    for (int y = border; y < h - border; ++y)
    {
        for (int x = border; x < w - border; ++x)
        {
            const size_t idx = static_cast<size_t>(y) * w + x;
            const float r = resp[idx];
            if (r < thresh || mask[idx] == 0) continue;
            bool is_max = true;
            for (int dy = -1; dy <= 1 && is_max; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    if (dx == 0 && dy == 0) continue;
                    const float rn = resp[idx + static_cast<size_t>(dy) * w + dx];
                    if (rn > r || (rn == r && (dy < 0 || (dy == 0 && dx < 0))))
                    {
                        is_max = false;
                        break;
                    }
                }
            }
            if (is_max) cands.push_back(Cand{r, x, y});
        }
    }
    const auto tc5 = nowc();
    std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.r > b.r; });
    const auto tc6 = nowc();

    const double min_dist = m_param.m_min_dist;
    const double min_dist2 = min_dist * min_dist;
    const double cell = std::max(min_dist, 1.0);
    const int gw = static_cast<int>(w / cell) + 2;
    const int gh = static_cast<int>(h / cell) + 2;
    std::vector<std::vector<Vec2>> grid(static_cast<size_t>(gw) * gh);
    auto cellOf = [&](const Vec2 &pt) {
        int cx = static_cast<int>(pt.x() / cell);
        int cy = static_cast<int>(pt.y() / cell);
        cx = std::max(0, std::min(cx, gw - 1));
        cy = std::max(0, std::min(cy, gh - 1));
        return std::pair<int, int>(cx, cy);
    };
    for (const auto &e : existing)
    {
        const auto c = cellOf(e);
        grid[static_cast<size_t>(c.second) * gw + c.first].push_back(e);
    }
    auto tooClose = [&](const Vec2 &pt) {
        const int cx = std::max(0, std::min(static_cast<int>(pt.x() / cell), gw - 1));
        const int cy = std::max(0, std::min(static_cast<int>(pt.y() / cell), gh - 1));
        for (int yy = std::max(0, cy - 1); yy <= std::min(gh - 1, cy + 1); ++yy)
        {
            for (int xx = std::max(0, cx - 1); xx <= std::min(gw - 1, cx + 1); ++xx)
            {
                const auto &bucket = grid[static_cast<size_t>(yy) * gw + xx];
                for (const auto &p : bucket)
                {
                    const double dx = p.x() - pt.x();
                    const double dy = p.y() - pt.y();
                    if (dx * dx + dy * dy < min_dist2) return true;
                }
            }
        }
        return false;
    };
    for (const auto &c : cands)
    {
        if (static_cast<int>(corners.size()) >= m_param.m_max_corners) break;
        const Vec2 pt(static_cast<double>(c.x), static_cast<double>(c.y));
        if (tooClose(pt)) continue;
        corners.push_back(pt);
        const auto cc = cellOf(pt);
        grid[static_cast<size_t>(cc.second) * gw + cc.first].push_back(pt);
    }
    const auto tc7 = nowc();
    if (prof)
    {
        std::cout << "[corner] grad=" << msc(tc0, tc1) << " mask=" << msc(tc1, tc2)
                  << " boxresp=" << msc(tc2, tc4) << " cand=" << msc(tc4, tc6)
                  << " cands=" << cands.size() << " out=" << corners.size()
                  << " total=" << msc(tc0, tc7) << std::endl;
    }
    return corners;
}

}  // namespace vins
