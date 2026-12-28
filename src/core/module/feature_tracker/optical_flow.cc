#include "module/feature_tracker/optical_flow.h"

#include <algorithm>
#ifdef __AVX2__
#include <immintrin.h>
#endif
#include <cmath>
#include <cstring>

namespace vins {
namespace {

constexpr int kMaxWin = 31;

float ToLevel(float u, int l)
{
    const double s = static_cast<double>(1 << l);
    return static_cast<float>((u + 0.5) / s - 0.5);
}

float FromLevel(float u_l, int l)
{
    const double s = static_cast<double>(1 << l);
    return static_cast<float>((u_l + 0.5) * s - 0.5);
}

inline bool SampleBilinear(const std::vector<float> &img, int w, int h, float x, float y, float &val)
{
    if (x < 0.f || y < 0.f || x > w - 1.f || y > h - 1.f)
    {
        return false;
    }
    const int x0 = static_cast<int>(x);
    const int y0 = static_cast<int>(y);
    const int x1 = std::min(x0 + 1, w - 1);
    const int y1 = std::min(y0 + 1, h - 1);
    const float ax = x - x0;
    const float ay = y - y0;
    const float v00 = img[y0 * w + x0];
    const float v01 = img[y0 * w + x1];
    const float v10 = img[y1 * w + x0];
    const float v11 = img[y1 * w + x1];
    val = (1 - ay) * ((1 - ax) * v00 + ax * v01) + ay * ((1 - ax) * v10 + ax * v11);
    return true;
}

void ComputeGradient(PyrLevel &lv)
{
    const int w = lv.w, h = lv.h;
    lv.gx.resize(static_cast<size_t>(w) * h);
    lv.gy.resize(static_cast<size_t>(w) * h);
    if (w <= 0 || h <= 0)
    {
        return;
    }
    const float *im = lv.img.data();
    float *gx = lv.gx.data();
    float *gy = lv.gy.data();
    const int w1 = w - 1, h1 = h - 1;
#ifdef __AVX2__
    const __m256 half = _mm256_set1_ps(0.5f);
#endif
    for (int y = 0; y < h; ++y)
    {
        const float *r = im + static_cast<size_t>(y) * w;
        const float *ru = im + static_cast<size_t>(y > 0 ? y - 1 : 0) * w;
        const float *rd = im + static_cast<size_t>(y < h1 ? y + 1 : h1) * w;
        float *gxr = gx + static_cast<size_t>(y) * w;
        float *gyr = gy + static_cast<size_t>(y) * w;
        if (w > 1)
        {
            gxr[0] = r[1] - r[0];
            gxr[w1] = r[w1] - r[w1 - 1];
            int x = 1;
#ifdef __AVX2__
            for (; x + 8 <= w1; x += 8)
            {
                const __m256 a = _mm256_loadu_ps(r + x - 1);
                const __m256 b = _mm256_loadu_ps(r + x + 1);
                _mm256_storeu_ps(gxr + x, _mm256_mul_ps(half, _mm256_sub_ps(b, a)));
            }
#endif
            for (; x < w1; ++x)
            {
                gxr[x] = 0.5f * (r[x + 1] - r[x - 1]);
            }
        }
        else
        {
            gxr[0] = 0.f;
        }
        {
            int x = 0;
#ifdef __AVX2__
            for (; x + 8 <= w; x += 8)
            {
                const __m256 u = _mm256_loadu_ps(ru + x);
                const __m256 d = _mm256_loadu_ps(rd + x);
                _mm256_storeu_ps(gyr + x, _mm256_mul_ps(half, _mm256_sub_ps(d, u)));
            }
#endif
            for (; x < w; ++x)
            {
                gyr[x] = 0.5f * (rd[x] - ru[x]);
            }
        }
    }
}

void FillFromImage(const Image &img, int level, PyrLevel &lv)
{
    lv.w = img.m_width >> level;
    lv.h = img.m_height >> level;
    lv.img.resize(static_cast<size_t>(lv.w) * lv.h);
    if (level == 0)
    {
        for (int y = 0; y < lv.h; ++y)
        {
            const uchar *src = img.row(y);
            float *dst = &lv.img[y * lv.w];
            int x = 0;
#ifdef __AVX2__
            for (; x + 8 <= lv.w; x += 8)
            {
                const __m128i v8 = _mm_loadl_epi64(reinterpret_cast<const __m128i *>(src + x));
                _mm256_storeu_ps(dst + x, _mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(v8)));
            }
#endif
            for (; x < lv.w; ++x) dst[x] = static_cast<float>(src[x]);
        }
    }
    else
    {
        const int n = 1 << level;
        const float inv = 1.f / (n * n);
        for (int y = 0; y < lv.h; ++y)
        {
            for (int x = 0; x < lv.w; ++x)
            {
                const int sx = x << level;
                const int sy = y << level;
                float sum = 0.f;
                for (int dy = 0; dy < n; ++dy)
                {
                    const int py = std::min(sy + dy, img.m_height - 1);
                    const uchar *src = img.row(py);
                    for (int dx = 0; dx < n; ++dx)
                    {
                        const int px = std::min(sx + dx, img.m_width - 1);
                        sum += src[px];
                    }
                }
                lv.img[y * lv.w + x] = sum * inv;
            }
        }
    }
    ComputeGradient(lv);
}

// 在某一层做 LK 迭代：
//   - 预先计算 prev 的模板（像素/梯度）与固定 A 矩阵（窗口内像素的整数偏移 + 固定的亚像素权重）
//   - 迭代时每像素只采样 cur 一次，且直接整数索引（无函数调用/逐像素 floor）
bool TrackAtLevelScalar(const PyrLevel &prev, const PyrLevel &cur,
                        const Vec2 &p, Vec2 &q, int win, int max_iter)
{
    const int hw = win / 2;
    float tp[kMaxWin * kMaxWin];
    float tgx[kMaxWin * kMaxWin];
    float tgy[kMaxWin * kMaxWin];
    int16_t offx[kMaxWin * kMaxWin];
    int16_t offy[kMaxWin * kMaxWin];

    const float pxf = static_cast<float>(p.x());
    const float pyf = static_cast<float>(p.y());
    const int px0 = static_cast<int>(std::floor(pxf));
    const int py0 = static_cast<int>(std::floor(pyf));
    const float ax = pxf - px0;
    const float ay = pyf - py0;
    const float w00 = (1.f - ax) * (1.f - ay);
    const float w01 = ax * (1.f - ay);
    const float w10 = (1.f - ax) * ay;
    const float w11 = ax * ay;

    const int pw = prev.w, ph = prev.h;
    const float *pimg = prev.img.data();
    const float *pgx = prev.gx.data();
    const float *pgy = prev.gy.data();

    double a = 0.0, b = 0.0, c = 0.0;
    int cnt = 0;
    for (int dy = -hw; dy <= hw; ++dy)
    {
        const int iy = py0 + dy;
        if (iy < 0 || iy >= ph - 1) continue;
        for (int dx = -hw; dx <= hw; ++dx)
        {
            const int ix = px0 + dx;
            if (ix < 0 || ix >= pw - 1) continue;
            const int i00 = iy * pw + ix;
            const int i10 = i00 + pw;
            const float ip = pimg[i00] * w00 + pimg[i00 + 1] * w01 + pimg[i10] * w10 + pimg[i10 + 1] * w11;
            const float gx = pgx[i00] * w00 + pgx[i00 + 1] * w01 + pgx[i10] * w10 + pgx[i10 + 1] * w11;
            const float gy = pgy[i00] * w00 + pgy[i00 + 1] * w01 + pgy[i10] * w10 + pgy[i10 + 1] * w11;
            tp[cnt] = ip;
            tgx[cnt] = gx;
            tgy[cnt] = gy;
            offx[cnt] = static_cast<int16_t>(dx);
            offy[cnt] = static_cast<int16_t>(dy);
            a += static_cast<double>(gx) * gx;
            b += static_cast<double>(gx) * gy;
            c += static_cast<double>(gy) * gy;
            ++cnt;
        }
    }
    if (cnt < (win * win) / 4)
    {
        return false;
    }
    const double det = a * c - b * b;
    if (std::abs(det) < 1e-12)
    {
        return false;
    }
    const double inv00 = c / det;
    const double inv01 = -b / det;
    const double inv11 = a / det;

    const int cw = cur.w, ch = cur.h;
    const float *cimg = cur.img.data();

    double qx_d = q.x();
    double qy_d = q.y();
    for (int iter = 0; iter < max_iter; ++iter)
    {
        const float qxf = static_cast<float>(qx_d);
        const float qyf = static_cast<float>(qy_d);
        const int qx0 = static_cast<int>(std::floor(qxf));
        const int qy0 = static_cast<int>(std::floor(qyf));
        const float cax = qxf - qx0;
        const float cay = qyf - qy0;
        const float c00 = (1.f - cax) * (1.f - cay);
        const float c01 = cax * (1.f - cay);
        const float c10 = (1.f - cax) * cay;
        const float c11 = cax * cay;

        double bx = 0.0, by = 0.0;
        for (int k = 0; k < cnt; ++k)
        {
            const int ix = qx0 + offx[k];
            const int iy = qy0 + offy[k];
            if (ix < 0 || iy < 0 || ix >= cw - 1 || iy >= ch - 1) continue;
            const int i00 = iy * cw + ix;
            const int i10 = i00 + cw;
            const float ic = cimg[i00] * c00 + cimg[i00 + 1] * c01 + cimg[i10] * c10 + cimg[i10 + 1] * c11;
            const double it = static_cast<double>(tp[k] - ic);
            bx += tgx[k] * it;
            by += tgy[k] * it;
        }
        const double du = inv00 * bx + inv01 * by;
        const double dv = inv01 * bx + inv11 * by;
        qx_d += du;
        qy_d += dv;
        if (du * du + dv * dv < 1e-4)
        {
            break;
        }
    }
    q.x() = qx_d;
    q.y() = qy_d;
    return true;
}

#ifdef __AVX2__
inline double HSum256(__m256 v)
{
    __m128 lo = _mm256_castps256_ps128(v);
    __m128 hi = _mm256_extractf128_ps(v, 1);
    lo = _mm_add_ps(lo, hi);
    lo = _mm_hadd_ps(lo, lo);
    lo = _mm_hadd_ps(lo, lo);
    return static_cast<double>(_mm_cvtss_f32(lo));
}
#endif

// AVX2 快速路径：完整窗口（无裁剪）时按行向量化迭代；其余情况回退标量实现
bool TrackAtLevel(const PyrLevel &prev, const PyrLevel &cur,
                  const Vec2 &p, Vec2 &q, int win, int max_iter)
{
#ifdef __AVX2__
    const int hw = win / 2;
    const float pxf = static_cast<float>(p.x());
    const float pyf = static_cast<float>(p.y());
    const int px0 = static_cast<int>(std::floor(pxf));
    const int py0 = static_cast<int>(std::floor(pyf));
    const int nvec = (win >= 16) ? 2 : 0;  // 2 个 8 宽向量块（16 像素），余下尾部标量
    const bool fast = (nvec > 0) &&
                      (px0 - hw >= 0) && (py0 - hw >= 0) &&
                      (px0 + hw + 3 < prev.w) && (py0 + hw + 1 < prev.h);
    if (!fast)
    {
        return TrackAtLevelScalar(prev, cur, p, q, win, max_iter);
    }

    // 模板按行存储（stride = win），与原实现同样的 double 顺序累加 a/b/c
    float tp_r[kMaxWin * kMaxWin];
    float tgx_r[kMaxWin * kMaxWin];
    float tgy_r[kMaxWin * kMaxWin];
    const float ax = pxf - px0;
    const float ay = pyf - py0;
    const float w00 = (1.f - ax) * (1.f - ay);
    const float w01 = ax * (1.f - ay);
    const float w10 = (1.f - ax) * ay;
    const float w11 = ax * ay;
    const int pw = prev.w;
    const float *pimg = prev.img.data();
    const float *pgx = prev.gx.data();
    const float *pgy = prev.gy.data();
    double a = 0.0, b = 0.0, c = 0.0;
    for (int dy = 0; dy < win; ++dy)
    {
        const int iy = py0 - hw + dy;
        const float *pi0 = pimg + static_cast<size_t>(iy) * pw + (px0 - hw);
        const float *pi1 = pi0 + pw;
        const float *pgx0 = pgx + static_cast<size_t>(iy) * pw + (px0 - hw);
        const float *pgx1 = pgx0 + pw;
        const float *pgy0 = pgy + static_cast<size_t>(iy) * pw + (px0 - hw);
        const float *pgy1 = pgy0 + pw;
        float *tpr = tp_r + dy * win;
        float *tgxr = tgx_r + dy * win;
        float *tgyr = tgy_r + dy * win;
        const __m256 vw00 = _mm256_set1_ps(w00);
        const __m256 vw01 = _mm256_set1_ps(w01);
        const __m256 vw10 = _mm256_set1_ps(w10);
        const __m256 vw11 = _mm256_set1_ps(w11);
        int dx = 0;
        for (; dx + 8 <= nvec * 8; dx += 8)
        {
            auto bil = [&](const float *r0, const float *r1) {
                const __m256 x0 = _mm256_loadu_ps(r0 + dx);
                const __m256 x1 = _mm256_loadu_ps(r0 + dx + 1);
                const __m256 y0 = _mm256_loadu_ps(r1 + dx);
                const __m256 y1 = _mm256_loadu_ps(r1 + dx + 1);
                return _mm256_add_ps(
                    _mm256_add_ps(
                        _mm256_add_ps(_mm256_mul_ps(vw00, x0), _mm256_mul_ps(vw01, x1)),
                        _mm256_mul_ps(vw10, y0)),
                    _mm256_mul_ps(vw11, y1));
            };
            _mm256_storeu_ps(tpr + dx, bil(pi0, pi1));
            _mm256_storeu_ps(tgxr + dx, bil(pgx0, pgx1));
            _mm256_storeu_ps(tgyr + dx, bil(pgy0, pgy1));
        }
        for (; dx < win; ++dx)
        {
            tpr[dx] = pi0[dx] * w00 + pi0[dx + 1] * w01 + pi1[dx] * w10 + pi1[dx + 1] * w11;
            tgxr[dx] = pgx0[dx] * w00 + pgx0[dx + 1] * w01 + pgx1[dx] * w10 + pgx1[dx + 1] * w11;
            tgyr[dx] = pgy0[dx] * w00 + pgy0[dx + 1] * w01 + pgy1[dx] * w10 + pgy1[dx + 1] * w11;
        }
        // a/b/c 仍按原顺序 double 累加（与标量实现数值一致）
        for (int k = 0; k < win; ++k)
        {
            const double gx = static_cast<double>(tgxr[k]);
            const double gy = static_cast<double>(tgyr[k]);
            a += gx * static_cast<double>(tgxr[k]);
            b += gx * static_cast<double>(tgyr[k]);
            c += gy * static_cast<double>(tgyr[k]);
        }
    }
    if (win * win < (win * win) / 4)
    {
        return false;
    }
    const double det = a * c - b * b;
    if (std::abs(det) < 1e-12)
    {
        return false;
    }
    const double inv00 = c / det;
    const double inv01 = -b / det;
    const double inv11 = a / det;

    const int cw = cur.w, ch = cur.h;
    const float *cimg = cur.img.data();
    double qx_d = q.x();
    double qy_d = q.y();
    for (int iter = 0; iter < max_iter; ++iter)
    {
        const float qxf = static_cast<float>(qx_d);
        const float qyf = static_cast<float>(qy_d);
        const int qx0 = static_cast<int>(std::floor(qxf));
        const int qy0 = static_cast<int>(std::floor(qyf));
        // 迭代中若接近图像边界，回退标量（重算模板，正确性优先）
        if (qx0 - hw < 0 || qy0 - hw < 0 || qx0 + hw + 3 >= cw || qy0 + hw + 1 >= ch)
        {
            q.x() = qx_d;
            q.y() = qy_d;
            return TrackAtLevelScalar(prev, cur, p, q, win, max_iter);
        }
        const float cax = qxf - qx0;
        const float cay = qyf - qy0;
        const __m256 c0x = _mm256_set1_ps(1.f - cax);
        const __m256 c1x = _mm256_set1_ps(cax);
        const __m256 c0y = _mm256_set1_ps(1.f - cay);
        const __m256 c1y = _mm256_set1_ps(cay);
        __m256 bxv = _mm256_setzero_ps();
        __m256 byv = _mm256_setzero_ps();
        double bx_s = 0.0, by_s = 0.0;
        const int basex = qx0 - hw;
        for (int dy = 0; dy < win; ++dy)
        {
            const int y = qy0 - hw + dy;
            const float *row0 = cimg + static_cast<size_t>(y) * cw + basex;
            const float *row1 = row0 + cw;
            const int kbase = dy * win;
            for (int g = 0; g < nvec; ++g)
            {
                const int x = g * 8;
                const __m256 r0 = _mm256_loadu_ps(row0 + x);
                const __m256 r1 = _mm256_loadu_ps(row1 + x);
                const __m256 r0b = _mm256_loadu_ps(row0 + x + 1);
                const __m256 r1b = _mm256_loadu_ps(row1 + x + 1);
                const __m256 a0 = _mm256_add_ps(_mm256_mul_ps(c0y, r0), _mm256_mul_ps(c1y, r1));
                const __m256 a1 = _mm256_add_ps(_mm256_mul_ps(c0y, r0b), _mm256_mul_ps(c1y, r1b));
                const __m256 ic = _mm256_add_ps(_mm256_mul_ps(c0x, a0), _mm256_mul_ps(c1x, a1));
                const int k = kbase + x;
                const __m256 it = _mm256_sub_ps(_mm256_loadu_ps(tp_r + k), ic);
                bxv = _mm256_add_ps(bxv, _mm256_mul_ps(_mm256_loadu_ps(tgx_r + k), it));
                byv = _mm256_add_ps(byv, _mm256_mul_ps(_mm256_loadu_ps(tgy_r + k), it));
            }
            // 尾部像素（标量，double 累加）
            for (int dx = nvec * 8; dx < win; ++dx)
            {
                const float *r0p = row0 + dx;
                const float *r1p = row1 + dx;
                const float ic = (1.f - cax) * ((1.f - cay) * r0p[0] + cay * r1p[0]) +
                                 cax * ((1.f - cay) * r0p[1] + cay * r1p[1]);
                const int k = kbase + dx;
                const double it = static_cast<double>(tp_r[k] - ic);
                bx_s += static_cast<double>(tgx_r[k]) * it;
                by_s += static_cast<double>(tgy_r[k]) * it;
            }
        }
        const double bx = bx_s + HSum256(bxv);
        const double by = by_s + HSum256(byv);
        const double du = inv00 * bx + inv01 * by;
        const double dv = inv01 * bx + inv11 * by;
        qx_d += du;
        qy_d += dv;
        if (du * du + dv * dv < 1e-4)
        {
            break;
        }
    }
    q.x() = qx_d;
    q.y() = qy_d;
    return true;
#else
    return TrackAtLevelScalar(prev, cur, p, q, win, max_iter);
#endif
}

}  // namespace

void ImagePyramid::build(const Image &img, int levels)
{
    if (img.empty())
    {
        m_levels.clear();
        return;
    }
    const int n = std::max(1, std::min(levels, 6));
    m_levels.resize(n);  // 复用已有 PyrLevel 的缓冲（尺寸不变时不重新分配）
    for (int l = 0; l < n; ++l)
    {
        FillFromImage(img, l, m_levels[l]);
    }
}

void trackPoints(const ImagePyramid &prev_pyr, const ImagePyramid &cur_pyr,
                 const std::vector<Vec2> &prev_pts,
                 std::vector<Vec2> &cur_pts,
                 std::vector<uchar> &status,
                 const LkParam &param,
                 const std::vector<Vec2> *init_pts)
{
    cur_pts.resize(prev_pts.size());
    status.assign(prev_pts.size(), 0);
    if (prev_pyr.empty() || cur_pyr.empty() || prev_pts.empty())
    {
        return;
    }
    const int levels = std::min(prev_pyr.levels(), cur_pyr.levels());
    const int win = std::min(param.m_win, kMaxWin) | 1;
    const auto &pp = prev_pyr.data();
    const auto &cp = cur_pyr.data();

    const int npts = static_cast<int>(prev_pts.size());
    for (int i = 0; i < npts; ++i)
    {
        const Vec2 p0 = prev_pts[i];
        Vec2 q;
        bool ok = true;
        for (int l = levels - 1; l >= 0; --l)
        {
            const Vec2 p_l(ToLevel(static_cast<float>(p0.x()), l),
                           ToLevel(static_cast<float>(p0.y()), l));
            if (l == levels - 1)
            {
                if (init_pts != nullptr && i < init_pts->size())
                {
                    const Vec2 &q0 = (*init_pts)[i];
                    q = Vec2(ToLevel(static_cast<float>(q0.x()), l),
                             ToLevel(static_cast<float>(q0.y()), l));
                }
                else
                {
                    q = p_l;
                }
            }
            else
            {
                q.x() = FromLevel(static_cast<float>(q.x()), 1);
                q.y() = FromLevel(static_cast<float>(q.y()), 1);
            }
            if (!TrackAtLevel(pp[l], cp[l], p_l, q, win, param.m_max_iter))
            {
                ok = false;
                break;
            }
        }
        if (!ok)
        {
            cur_pts[i] = p0;
            status[i] = 0;
            continue;
        }
        cur_pts[i] = q;
        status[i] = 1;
    }
}

void trackPoints(const Image &prev, const Image &cur,
                 const std::vector<Vec2> &prev_pts,
                 std::vector<Vec2> &cur_pts,
                 std::vector<uchar> &status,
                 const LkParam &param,
                 const std::vector<Vec2> *init_pts)
{
    if (prev.empty() || cur.empty())
    {
        cur_pts.resize(prev_pts.size());
        status.assign(prev_pts.size(), 0);
        return;
    }
    ImagePyramid prev_pyr, cur_pyr;
    prev_pyr.build(prev, param.m_levels);
    cur_pyr.build(cur, param.m_levels);
    trackPoints(prev_pyr, cur_pyr, prev_pts, cur_pts, status, param, init_pts);
}

}  // namespace vins
