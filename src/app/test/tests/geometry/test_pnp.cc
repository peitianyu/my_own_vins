#include "app/test/core/gtest.h"

#include "module/geometry/pnp.h"

#include <random>

using namespace vins;

TEST(Pnp, RecoversPoseFromPerturbedInit)
{
    const Pose3D T_true(Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Vec3(0.1, 0.2, 0.9).normalized())),
                        Point3D(1.0, -0.5, 0.3));

    // 相机前方若干 3D 点（世界系）+ 归一化观测
    std::mt19937 gen(21);
    std::uniform_real_distribution<double> d(-1.0, 1.0);
    std::vector<Point3D> pts;
    std::vector<Vec2> obs;
    while (pts.size() < 12)
    {
        // 在相机局部系生成点（z 在前方 1.5~4m）
        const Vec3 pc(d(gen) * 1.0, d(gen) * 0.8, 1.5 + std::abs(d(gen)) * 2.5);
        const Vec3 pw = T_true.R() * pc + T_true.t();
        pts.emplace_back(pw);
        obs.emplace_back(pc.x() / pc.z(), pc.y() / pc.z());
    }

    // 扰动初值
    Pose3D pose = T_true;
    Eigen::Matrix<double, 6, 1> delta;
    delta << 0.12, -0.08, 0.05, 0.02, -0.04, 0.03;
    pose = pose.boxPlus(delta);

    double final_cost = 0.0;
    const bool ok = solvePoseByPnp(pts, obs, pose, 1e-4, &final_cost);
    ASSERT_TRUE(ok);
    ASSERT_NEAR((pose.t() - T_true.t()).norm(), 0.0, 1e-6);
    const double rot_err = 2.0 * (pose.q().inverse() * T_true.q()).vec().norm();
    ASSERT_NEAR(rot_err, 0.0, 1e-6);
    ASSERT_LT(final_cost, 1e-10);
}

TEST(Pnp, TooFewPointsFails)
{
    std::vector<Point3D> pts = {Point3D(0, 0, 2), Point3D(1, 0, 2), Point3D(0, 1, 2)};
    std::vector<Vec2> obs = {Vec2(0, 0), Vec2(0.5, 0), Vec2(0, 0.5)};
    Pose3D pose;
    ASSERT_FALSE(solvePoseByPnp(pts, obs, pose));
}
