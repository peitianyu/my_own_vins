#include "app/test/core/gtest.h"
#include "app/test/core/synth.h"

#include "module/camera/pinhole_radtan.h"
#include "module/feature_tracker/feature_tracker.h"

#include <set>

using namespace vins;

namespace {

PinholeRadtanParam MakePinhole()
{
    PinholeRadtanParam p;
    p.m_fx = 500.0;
    p.m_fy = 500.0;
    p.m_cx = 320.0;
    p.m_cy = 240.0;
    return p;
}

}  // namespace

TEST(FeatureTracker, FirstFrameDetectsAndComputesNorm)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 60.0);
    const Image img = synth::MakeBlobImage(640, 480, centers);
    const PinholeRadtan cam(MakePinhole(), 640, 480);

    FeatureTrackerConfig cfg;
    cfg.m_max_cnt = 40;
    cfg.m_min_dist = 30.0;
    FeatureTracker tracker(&cam, cfg);

    const FrameFeatures feats = tracker.track(img, 1.0);
    ASSERT_EQ(feats.size(), centers.size());

    std::set<int> ids;
    for (const auto &f : feats)
    {
        ids.insert(f.m_id);
        // 无畸变针孔：norm = (uv - c) / f
        const Vec2 expect((f.m_obs.m_uv.x() - 320.0) / 500.0,
                          (f.m_obs.m_uv.y() - 240.0) / 500.0);
        ASSERT_NEAR((f.m_obs.m_norm - expect).norm(), 0.0, 1e-9);
        ASSERT_NEAR(f.m_obs.m_vel.norm(), 0.0, 1e-12);  // 第一帧无速度
    }
    ASSERT_EQ(ids.size(), feats.size());
}

TEST(FeatureTracker, TracksTranslationAndVelocity)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 60.0);
    const Vec2 shift(2.0, 1.0);  // 每帧平移 (2,1) 像素
    const double dt = 0.05;      // 20 Hz

    const PinholeRadtan cam(MakePinhole(), 640, 480);
    FeatureTrackerConfig cfg;
    cfg.m_max_cnt = 40;
    cfg.m_min_dist = 30.0;
    cfg.m_quality = 0.01;
    FeatureTracker tracker(&cam, cfg);

    const Image img0 = synth::MakeBlobImage(640, 480, centers);
    const FrameFeatures f0 = tracker.track(img0, 10.0);
    ASSERT_GT(f0.size(), 0u);

    std::vector<Vec2> c1 = centers;
    for (auto &c : c1) c += shift;
    const Image img1 = synth::MakeBlobImage(640, 480, c1);
    const FrameFeatures f1 = tracker.track(img1, 10.0 + dt);
    ASSERT_GT(f1.size(), 0u);

    // 检查上一帧的特征被成功跟踪（同 id 保留），且位移/速度正确
    int tracked = 0;
    for (const auto &f : f1)
    {
        for (const auto &g : f0)
        {
            if (g.m_id != f.m_id) continue;
            ++tracked;
            ASSERT_NEAR((f.m_obs.m_uv - (g.m_obs.m_uv + shift)).norm(), 0.0, 0.25);
            // 归一化平面速度 = shift / fx / dt
            const Vec2 expect_vel = shift / 500.0 / dt;
            ASSERT_NEAR((f.m_obs.m_vel - expect_vel).norm(), 0.0, 0.25 / 500.0 / dt);
        }
    }
    ASSERT_EQ(tracked, static_cast<int>(f0.size()));  // 所有第一帧特征都应被跟踪上

    // 第二帧特征数不超过 max_cnt，且没有重复 id
    ASSERT_LE(static_cast<int>(f1.size()), cfg.m_max_cnt);
    std::set<int> ids;
    for (const auto &f : f1) ids.insert(f.m_id);
    ASSERT_EQ(ids.size(), f1.size());
}

TEST(FeatureTracker, LostFeaturesGetNewIds)
{
    const auto centers = synth::GridCenters(640, 480, 5, 4, 60.0);
    const PinholeRadtan cam(MakePinhole(), 640, 480);
    FeatureTrackerConfig cfg;
    cfg.m_max_cnt = 40;
    cfg.m_min_dist = 30.0;
    FeatureTracker tracker(&cam, cfg);

    const Image img0 = synth::MakeBlobImage(640, 480, centers);
    const FrameFeatures f0 = tracker.track(img0, 1.0);
    ASSERT_GT(f0.size(), 0u);
    const int max_id0 = tracker.nextFeatureId();

    // 第二帧换成完全不同的位置 -> 旧特征跟踪失败，全部补充为新 id
    const auto centers2 = synth::GridCenters(640, 480, 5, 4, 60.0);
    std::vector<Vec2> shifted;
    for (const auto &c : centers2)
        shifted.push_back(c + Vec2(0.0, 70.0));
    const Image img1 = synth::MakeBlobImage(640, 480, shifted);
    const FrameFeatures f1 = tracker.track(img1, 1.05);
    ASSERT_GT(f1.size(), 0u);

    int reused = 0;
    for (const auto &f : f1)
    {
        if (f.m_id < max_id0) ++reused;
    }
    // 位移 70px 远离所有原位置，原有特征要么丢失要么重检测为新 id
    ASSERT_LT(reused, static_cast<int>(f0.size()));
    ASSERT_GT(tracker.nextFeatureId(), max_id0);
}

TEST(FeatureTracker, ResetClearsState)
{
    const auto centers = synth::GridCenters(320, 240, 3, 2, 40.0);
    const PinholeRadtan cam(MakePinhole(), 640, 480);
    FeatureTracker tracker(&cam);

    const Image img = synth::MakeBlobImage(320, 240, centers);
    const FrameFeatures f0 = tracker.track(img, 1.0);
    ASSERT_GT(f0.size(), 0u);
    ASSERT_GT(tracker.nextFeatureId(), 0);

    tracker.reset();
    ASSERT_EQ(tracker.nextFeatureId(), 0);
    ASSERT_TRUE(tracker.prevImage().empty());
}

TEST(FeatureTracker, SeedZeroVelocityWithoutCamera)
{
    // 无相机模型时 norm = uv，仅验证不崩且输出正常
    const auto centers = synth::GridCenters(320, 240, 3, 2, 40.0);
    const Image img = synth::MakeBlobImage(320, 240, centers);
    FeatureTracker tracker(nullptr);
    const FrameFeatures f = tracker.track(img, 1.0);
    ASSERT_GT(f.size(), 0u);
    for (const auto &ff : f)
    {
        ASSERT_NEAR((ff.m_obs.m_norm - ff.m_obs.m_uv).norm(), 0.0, 1e-12);
    }
}

TEST(FeatureTracker, StereoMatchesRightImage)
{
    const auto centers = synth::GridCenters(640, 480, 4, 3, 80.0);  // 12 个斑点
    const double disparity = 8.0;  // 右目图像内容整体左移 8 像素（标准立体校正后）
    std::vector<Vec2> right_centers;
    for (const auto &c : centers) right_centers.push_back(c + Vec2(-disparity, 0.0));
    const Image imgL = synth::MakeBlobImage(640, 480, centers);
    const Image imgR = synth::MakeBlobImage(640, 480, right_centers);

    PinholeRadtanParam pp;
    pp.m_fx = 500.0;
    pp.m_fy = 500.0;
    pp.m_cx = 320.0;
    pp.m_cy = 240.0;
    const PinholeRadtan cam0(pp, 640, 480);
    const PinholeRadtan cam1(pp, 640, 480);

    FeatureTrackerConfig cfg;
    cfg.m_max_cnt = 40;
    cfg.m_min_dist = 30.0;
    FeatureTracker tracker(&cam0, &cam1, cfg);

    const FrameFeatures feats = tracker.trackStereo(imgL, imgR, 1.0);
    ASSERT_GT(feats.size(), 0u);

    int matched = 0;
    for (const auto &f : feats)
    {
        if (!f.m_obs.m_has_right) continue;
        ++matched;
        const Vec2 diff = f.m_obs.m_uv_right - (f.m_obs.m_uv + Vec2(-disparity, 0.0));
        ASSERT_NEAR(diff.norm(), 0.0, 0.4);
        const Vec2 expect_nr = f.m_obs.m_norm + Vec2(-disparity / 500.0, 0.0);
        ASSERT_NEAR((f.m_obs.m_norm_right - expect_nr).norm(), 0.0, 1e-9);
    }
    ASSERT_EQ(matched, static_cast<int>(centers.size()));
}
