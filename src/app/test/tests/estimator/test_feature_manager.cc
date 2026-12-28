#include "app/test/core/gtest.h"

#include "module/estimator/feature_manager.h"

using namespace vins;

TEST(FeatureManager, StereoAndTwoViewTriangulation)
{
    const Pose3D T_b_c0;                                        // cam0 == body
    const Pose3D T_b_c1(Eigen::Quaterniond::Identity(), Point3D(0.11, 0.0, 0.0));  // 右目在 +x 0.11m

    // 两帧 body 位姿（第二帧平移 0.2m）
    Pose3D pose[3];
    pose[0] = Pose3D();
    pose[1] = Pose3D(Eigen::Quaterniond::Identity(), Point3D(0.2, 0.0, 0.0));

    // 特征 A：双目观测（只在 frame0）
    Vec3 Pw_A(0.3, 0.1, 3.0);
    Vec3 Pc0_A = pose[0].R().transpose() * (Pw_A - pose[0].t()) - T_b_c0.t();  // 粗略：外参=单位
    Pc0_A = Pw_A;  // T_b_c0=I
    Vec3 Pc1_A = Pw_A - T_b_c1.t();
    FrameFeature fa;
    fa.m_id = 1;
    fa.m_obs.m_norm = Vec2(Pc0_A.x() / Pc0_A.z(), Pc0_A.y() / Pc0_A.z());
    fa.m_obs.m_has_right = true;
    fa.m_obs.m_norm_right = Vec2(Pc1_A.x() / Pc1_A.z(), Pc1_A.y() / Pc1_A.z());

    // 特征 B：帧 0、1 左目观测（单目两视图）
    Vec3 Pw_B(0.2, -0.1, 4.0);
    Vec3 Pc_B0 = pose[0].R().transpose() * (Pw_B - pose[0].t());
    Vec3 Pc_B1 = pose[1].R().transpose() * (Pw_B - pose[1].t());
    FrameFeature fb0, fb1;
    fb0.m_id = 2;
    fb0.m_obs.m_norm = Vec2(Pc_B0.x() / Pc_B0.z(), Pc_B0.y() / Pc_B0.z());
    fb1.m_id = 2;
    fb1.m_obs.m_norm = Vec2(Pc_B1.x() / Pc_B1.z(), Pc_B1.y() / Pc_B1.z());

    FeatureManager fm;
    fm.addFrameFeatures(0, {fa, fb0});
    fm.addFrameFeatures(1, {fb1});
    ASSERT_EQ(fm.featureCount(), 2);

    fm.triangulate(2, pose, T_b_c0, T_b_c1);
    const auto &tracks = fm.tracks();
    ASSERT_NEAR(tracks.at(1).m_inv_depth, 1.0 / 3.0, 1e-6);           // stereo
    ASSERT_NEAR(tracks.at(2).m_inv_depth, 1.0 / 4.0, 1e-4);           // two-view

    // prune 后保留（有深度且观测足）
    fm.prune(2);
    ASSERT_EQ(fm.featureCount(), 2);

    // dropFrame0：特征 1 观测变空被删；特征 2 start_frame 保持 0、观测剩 1 个、深度已重参数化
    const Pose3D T_w_c0_old = pose[0];
    const Pose3D T_w_c0_new = pose[1];
    fm.dropFrame0(T_w_c0_old, T_w_c0_new);
    ASSERT_TRUE(tracks.find(1) == tracks.end());
    ASSERT_TRUE(tracks.find(2) != tracks.end());
    ASSERT_EQ(tracks.at(2).m_start_frame, 0);
    ASSERT_EQ(tracks.at(2).size(), 1u);
    ASSERT_NEAR(tracks.at(2).m_inv_depth, 1.0 / 4.0, 1e-6);  // P_c_new.z 仍为 4
    // prune(2)：单目特征只剩 1 个观测（非 stereo）-> 被剪掉
    fm.prune(2);
    ASSERT_TRUE(tracks.find(2) == tracks.end());
}

TEST(FeatureManager, PruneUntriangulable)
{
    FeatureManager fm;
    FrameFeature f;
    f.m_id = 5;
    f.m_obs.m_norm = Vec2(0.1, 0.1);
    f.m_obs.m_has_right = false;
    fm.addFrameFeatures(0, {f});
    ASSERT_EQ(fm.featureCount(), 1);
    fm.prune(2);
    ASSERT_EQ(fm.featureCount(), 1);  // 只有 1 个观测，等待下一帧

    FrameFeature f1 = f;
    fm.addFrameFeatures(1, {f1});
    ASSERT_EQ(fm.tracks().at(5).size(), 2u);
    // 未三角化（inv_depth<=0）且已有 2 个观测 -> prune 丢弃
    fm.prune(2);
    ASSERT_EQ(fm.featureCount(), 0);
}
