#include "app/test/core/gtest.h"
#include "app/test/core/synth.h"
#include "module/feature_tracker/optical_flow.h"

using namespace vins;

TEST(OpticalFlow, ZeroShift)
{
    const auto centers = synth::GridCenters(320, 240, 4, 3, 40.0);
    const Image img = synth::MakeBlobImage(320, 240, centers);

    std::vector<Vec2> prev_pts = centers;
    std::vector<Vec2> cur_pts;
    std::vector<uchar> status;
    trackPoints(img, img, prev_pts, cur_pts, status);

    ASSERT_EQ(status.size(), centers.size());
    double max_err = 0.0;
    for (size_t i = 0; i < centers.size(); ++i)
    {
        ASSERT_TRUE(status[i] == 1);
        max_err = std::max(max_err, (cur_pts[i] - centers[i]).norm());
    }
    ASSERT_NEAR(max_err, 0.0, 1e-3);
}

TEST(OpticalFlow, SmallShiftRecovery)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 50.0);
    const Vec2 shift(5.3, -3.7);

    const Image prev = synth::MakeBlobImage(640, 480, centers);
    std::vector<Vec2> centers_shifted = centers;
    for (auto &c : centers_shifted) c += shift;
    const Image cur = synth::MakeBlobImage(640, 480, centers_shifted);

    std::vector<Vec2> cur_pts;
    std::vector<uchar> status;
    trackPoints(prev, cur, centers, cur_pts, status);

    int ok = 0;
    double max_err = 0.0;
    for (size_t i = 0; i < centers.size(); ++i)
    {
        if (!status[i]) continue;
        ++ok;
        max_err = std::max(max_err, (cur_pts[i] - (centers[i] + shift)).norm());
    }
    ASSERT_EQ(ok, static_cast<int>(centers.size()));
    ASSERT_NEAR(max_err, 0.0, 0.25);
}

TEST(OpticalFlow, LargeShiftWithPyramid)
{
    const auto centers = synth::GridCenters(640, 480, 4, 3, 80.0);
    const Vec2 shift(14.0, 6.0);

    const Image prev = synth::MakeBlobImage(640, 480, centers, 5.0);
    std::vector<Vec2> centers_shifted = centers;
    for (auto &c : centers_shifted) c += shift;
    const Image cur = synth::MakeBlobImage(640, 480, centers_shifted, 5.0);

    std::vector<Vec2> cur_pts;
    std::vector<uchar> status;
    LkParam param;
    param.m_levels = 3;
    param.m_win = 21;
    trackPoints(prev, cur, centers, cur_pts, status, param);

    int ok = 0;
    double sum_err = 0.0;
    for (size_t i = 0; i < centers.size(); ++i)
    {
        if (!status[i]) continue;
        ++ok;
        sum_err += (cur_pts[i] - (centers[i] + shift)).norm();
    }
    ASSERT_GT(ok, static_cast<int>(centers.size() * 3 / 4));
    ASSERT_LT(sum_err / ok, 0.5);
}

TEST(OpticalFlow, BorderPointFails)
{
    const Image img = synth::MakeBlobImage(200, 150, synth::GridCenters(200, 150, 2, 2, 40.0));
    // 第二个点选在斑点边缘（有纹理），第一个点太靠图像边界
    std::vector<Vec2> prev_pts = {Vec2(2.0, 2.0), Vec2(44.0, 44.0)};
    std::vector<Vec2> cur_pts;
    std::vector<uchar> status;
    trackPoints(img, img, prev_pts, cur_pts, status);
    ASSERT_EQ(status.size(), 2u);
    ASSERT_TRUE(status[0] == 0);   // 太靠边，窗口大部分越界 -> 失败
    ASSERT_TRUE(status[1] == 1);
}

TEST(OpticalFlow, UniformImageFails)
{
    Image img(200, 150);
    img.create(200, 150);  // 全 0 均匀图像
    std::vector<Vec2> prev_pts = {Vec2(100.0, 75.0)};
    std::vector<Vec2> cur_pts;
    std::vector<uchar> status;
    trackPoints(img, img, prev_pts, cur_pts, status);
    ASSERT_TRUE(status[0] == 0);  // 无纹理 -> 退化
}
