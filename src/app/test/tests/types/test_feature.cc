#include "app/test/core/gtest.h"
#include "types/feature.h"

using namespace vins;

TEST(Feature, ObsDefaults)
{
    const FeatureObs obs;
    ASSERT_NEAR(obs.m_uv.norm(), 0.0, 1e-12);
    ASSERT_NEAR(obs.m_norm.norm(), 0.0, 1e-12);
    ASSERT_FALSE(obs.m_has_right);
    ASSERT_NEAR(obs.m_td, 0.0, 1e-12);
    ASSERT_TRUE(!obs.ToStr().empty());
}

TEST(Feature, ObsStereoFields)
{
    FeatureObs obs;
    obs.m_uv = Vec2(320.5, 240.25);
    obs.m_norm = Vec2(0.12, -0.07);
    obs.m_vel = Vec2(0.01, 0.02);
    obs.m_has_right = true;
    obs.m_uv_right = Vec2(280.0, 240.0);
    obs.m_norm_right = Vec2(-0.05, -0.07);
    obs.m_td = 0.002;

    ASSERT_NEAR(obs.m_uv.x(), 320.5, 1e-12);
    ASSERT_TRUE(obs.m_has_right);
    ASSERT_NEAR(obs.m_uv_right.x(), 280.0, 1e-12);
    ASSERT_NEAR(obs.m_td, 0.002, 1e-12);
}

TEST(Feature, TrackFrameIndexing)
{
    FeatureTrack tr;
    ASSERT_TRUE(tr.empty());
    ASSERT_EQ(tr.endFrame(), -1);  // start_frame=0, size=0

    tr.m_id = 7;
    tr.m_start_frame = 3;
    tr.m_obs.resize(4);
    tr.m_used_num = 4;

    ASSERT_FALSE(tr.empty());
    ASSERT_EQ(tr.size(), 4u);
    ASSERT_EQ(tr.endFrame(), 6);
    ASSERT_NEAR(tr.m_inv_depth, -1.0, 1e-12);  // 默认未三角化
    ASSERT_TRUE(tr.m_valid);
}

TEST(Feature, FrameFeaturesContainer)
{
    FrameFeatures feats;
    ASSERT_TRUE(feats.empty());

    FrameFeature f1;
    f1.m_id = 1;
    f1.m_obs.m_uv = Vec2(10, 20);
    FrameFeature f2;
    f2.m_id = 2;
    f2.m_obs.m_uv = Vec2(30, 40);
    feats.push_back(f1);
    feats.push_back(f2);

    ASSERT_EQ(feats.size(), 2u);
    ASSERT_EQ(feats[0].m_id, 1);
    ASSERT_NEAR(feats[1].m_obs.m_uv.y(), 40.0, 1e-12);
}
