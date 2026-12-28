#include "app/test/core/gtest.h"

#include "module/geometry/triangulation.h"

#include <random>

using namespace vins;

TEST(Triangulation, StereoTriangulation)
{
    // 右相机在左相机 +x 方向 0.11 m 处（cam1 系 -> cam0 系：P_cam0 = R P_cam1 + t）
    const Pose3D T_cam0_cam1(Eigen::Quaterniond::Identity(), Point3D(0.11, 0.0, 0.0));

    std::mt19937 gen(11);
    std::uniform_real_distribution<double> dz(1.0, 20.0);
    std::uniform_real_distribution<double> dxy(-3.0, 3.0);

    for (int i = 0; i < 30; ++i)
    {
        const Vec3 P0(dxy(gen), dxy(gen) * 0.5, dz(gen));
        // 转到 cam1 系
        const Vec3 P1 = T_cam0_cam1.R().transpose() * (P0 - T_cam0_cam1.t());
        const Vec2 n0(P0.x() / P0.z(), P0.y() / P0.z());
        const Vec2 n1(P1.x() / P1.z(), P1.y() / P1.z());

        Vec3 out;
        ASSERT_TRUE(triangulateStereo(T_cam0_cam1, n0, n1, out));
        ASSERT_NEAR((out - P0).norm(), 0.0, 1e-9 * (1.0 + P0.norm()));
    }
}

TEST(Triangulation, StereoFailsBehind)
{
    const Pose3D T_cam0_cam1(Eigen::Quaterniond::Identity(), Point3D(0.11, 0.0, 0.0));
    // 点在相机后方（两目 z 均 < 0）
    const Vec3 P0(0.2, 0.1, -3.0);
    const Vec3 P1 = T_cam0_cam1.R().transpose() * (P0 - T_cam0_cam1.t());
    const Vec2 n0(P0.x() / P0.z(), P0.y() / P0.z());
    const Vec2 n1(P1.x() / P1.z(), P1.y() / P1.z());
    Vec3 out;
    ASSERT_FALSE(triangulateStereo(T_cam0_cam1, n0, n1, out));
}

TEST(Triangulation, TwoViewTriangulation)
{
    const Pose3D T_w_c0(Eigen::Quaterniond(Eigen::AngleAxisd(0.2, Vec3(0.1, 0.9, 0.3).normalized())),
                        Point3D(0.0, 0.0, 0.0));
    const Pose3D T_w_c1(Eigen::Quaterniond(Eigen::AngleAxisd(0.35, Vec3(0.2, 0.8, 0.5).normalized())),
                        Point3D(1.0, 0.2, 0.1));

    std::mt19937 gen(15);
    std::uniform_real_distribution<double> d(-1.5, 1.5);

    for (int i = 0; i < 30; ++i)
    {
        // 构造一个两帧前方都可见的 3D 点（用世界系坐标 + 检查深度）
        const Vec3 Pw(3.0 + d(gen), 3.0 + d(gen), 3.0 + d(gen));
        const Vec3 pc0 = T_w_c0.R().transpose() * (Pw - T_w_c0.t());
        const Vec3 pc1 = T_w_c1.R().transpose() * (Pw - T_w_c1.t());
        if (pc0.z() < 0.5 || pc1.z() < 0.5) continue;

        const Vec2 n0(pc0.x() / pc0.z(), pc0.y() / pc0.z());
        const Vec2 n1(pc1.x() / pc1.z(), pc1.y() / pc1.z());

        Point3D out;
        ASSERT_TRUE(triangulateTwoView(T_w_c0, T_w_c1, n0, n1, out));
        ASSERT_NEAR((out.vec() - Pw).norm(), 0.0, 1e-7 * (1.0 + Pw.norm()));
    }
}

TEST(Triangulation, TwoViewFailsBehind)
{
    const Pose3D T_w_c0;
    const Pose3D T_w_c1(Eigen::Quaterniond::Identity(), Point3D(1.0, 0.0, 0.0));
    // 由两相机后方的一个 3D 点 (0.2, 0.1, -3.0) 生成观测
    const Vec3 Pw(0.2, 0.1, -3.0);
    const Vec3 pc0 = Pw - T_w_c0.t();
    const Vec3 pc1 = Pw - T_w_c1.t();
    const Vec2 n0(pc0.x() / pc0.z(), pc0.y() / pc0.z());
    const Vec2 n1(pc1.x() / pc1.z(), pc1.y() / pc1.z());
    Point3D out;
    ASSERT_FALSE(triangulateTwoView(T_w_c0, T_w_c1, n0, n1, out));
}
