#include "app/test/core/gtest.h"
#include "app/test/core/synth.h"
#include "module/feature_tracker/corner_detector.h"

using namespace vins;

TEST(CornerDetector, DetectsBlobCenters)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 60.0);  // 20 个斑点
    const Image img = synth::MakeBlobImage(640, 480, centers);

    CornerDetectorParam param;
    param.m_max_corners = 150;
    param.m_quality = 0.01;
    param.m_min_dist = 30.0;
    param.m_block_size = 3;
    param.m_border = 8;
    CornerDetector detector(param);
    const auto corners = detector.detect(img);

    ASSERT_EQ(corners.size(), centers.size());
    // 每个角点必须靠近某个斑点中心
    for (const auto &c : corners)
    {
        double best = 1e9;
        for (const auto &ct : centers)
        {
            best = std::min(best, (c - ct).norm());
        }
        ASSERT_LT(best, 1.5);
    }
    // 与各斑点中心一一对应
    for (const auto &ct : centers)
    {
        double best = 1e9;
        for (const auto &c : corners) best = std::min(best, (c - ct).norm());
        ASSERT_LT(best, 1.5);
    }
}

TEST(CornerDetector, MaxCornersLimited)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 60.0);
    const Image img = synth::MakeBlobImage(640, 480, centers);

    CornerDetectorParam param;
    param.m_max_corners = 5;
    param.m_min_dist = 20.0;
    CornerDetector detector(param);
    const auto corners = detector.detect(img);
    ASSERT_EQ(corners.size(), 5u);
}

TEST(CornerDetector, MinDistanceRespected)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 60.0);
    const Image img = synth::MakeBlobImage(640, 480, centers);

    CornerDetectorParam param;
    param.m_max_corners = 150;
    param.m_min_dist = 150.0;  // 大于网格间距(约 130)
    CornerDetector detector(param);
    const auto corners = detector.detect(img);

    ASSERT_GT(corners.size(), 0u);
    ASSERT_LT(corners.size(), centers.size());
    for (size_t i = 0; i < corners.size(); ++i)
    {
        for (size_t j = i + 1; j < corners.size(); ++j)
        {
            ASSERT_GE((corners[i] - corners[j]).norm(), param.m_min_dist - 1e-6);
        }
    }
}

TEST(CornerDetector, AvoidsExistingPoints)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 60.0);
    const Image img = synth::MakeBlobImage(640, 480, centers);

    std::vector<Vec2> existing(centers.begin(), centers.begin() + 6);
    CornerDetectorParam param;
    param.m_max_corners = 150;
    param.m_min_dist = 30.0;
    CornerDetector detector(param);
    const auto corners = detector.detect(img, existing);

    for (const auto &c : corners)
    {
        for (const auto &e : existing)
        {
            ASSERT_GT((c - e).norm(), 30.0 - 1e-6);
        }
    }
    ASSERT_LE(corners.size(), centers.size() - existing.size());
}

TEST(CornerDetector, UniformImageNoCorner)
{
    Image img(320, 240);
    img.create(320, 240);  // 全 0
    CornerDetector detector;
    const auto corners = detector.detect(img);
    ASSERT_EQ(corners.size(), 0u);
}

TEST(CornerDetector, EmptyImage)
{
    const Image img;
    CornerDetector detector;
    ASSERT_EQ(detector.detect(img).size(), 0u);
}
