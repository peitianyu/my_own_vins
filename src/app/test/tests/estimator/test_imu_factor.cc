#include "app/test/core/gtest.h"

#include "module/estimator/factor/imu_factor.h"
#include "module/optimizer/optimizer.h"

#include <random>

using namespace vins;

namespace {

std::vector<std::pair<Vec3, Vec3>> MakeMotion(int n, double dt, uint32_t seed = 7)
{
    std::mt19937 gen(seed);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    std::vector<std::pair<Vec3, Vec3>> out;
    out.reserve(n);
    for (int i = 0; i < n; ++i)
    {
        const double t = i * dt;
        const Vec3 gyr(0.1 * std::sin(0.7 * t) + 0.01 * dist(gen),
                       0.2 * std::cos(0.3 * t) + 0.01 * dist(gen),
                       0.05 + 0.03 * std::sin(t));
        const Vec3 acc(0.5 * std::sin(0.5 * t) + 0.05 * dist(gen),
                       -0.2 * std::cos(0.4 * t) + 0.05 * dist(gen),
                       9.8 + 0.1 * std::sin(0.2 * t) + 0.05 * dist(gen));
        out.emplace_back(acc, gyr);
    }
    return out;
}

}  // namespace

TEST(ImuFactor, ResidualAndJacobianMatchesNumeric)
{
    const int n = 40;
    const double dt = 0.01;
    const auto motion = MakeMotion(n, dt);

    ImuNoiseParam noise;  // 默认非零噪声 -> sqrt_info 非单位阵
    const Vec3 ba(0.01, -0.02, 0.015);
    const Vec3 bg(0.002, -0.001, 0.003);

    ImuPreintegration pre(motion[0].first, motion[0].second, ba, bg, noise);
    for (int i = 1; i < n; ++i) pre.pushBack(dt, motion[i].first, motion[i].second);

    const Vec3 gravity(0.0, 0.0, 9.81);
    const auto sqrt_info = pre.sqrtInformation();
    ImuFactor factor(&pre, gravity, sqrt_info);

    Pose3D Ti(Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Vec3(0.1, 0.9, 0.2).normalized())),
              Point3D(0.5, -0.2, 0.1));
    SpeedBias Si(Vec3(0.3, -0.1, 0.2), Vec3(0.01, -0.02, 0.015), Vec3(0.002, -0.001, 0.003));
    Pose3D Tj(Eigen::Quaterniond(Eigen::AngleAxisd(0.5, Vec3(-0.3, 0.4, 0.8).normalized())),
              Point3D(0.8, 0.1, 0.3));
    SpeedBias Sj(Vec3(0.2, 0.1, -0.1), Vec3(0.015, -0.01, 0.02), Vec3(0.001, 0.002, 0.001));

    std::vector<const void *> params = {&Ti, &Si, &Tj, &Sj};
    Eigen::VectorXd res;
    std::vector<Eigen::MatrixXd> jacs;
    ASSERT_TRUE(factor.evaluate(params, res, jacs));
    ASSERT_EQ(res.size(), 15);
    ASSERT_EQ(jacs.size(), 4u);
    ASSERT_EQ(jacs[0].rows(), 15);
    ASSERT_EQ(jacs[0].cols(), 6);
    ASSERT_EQ(jacs[1].cols(), 9);
    ASSERT_EQ(jacs[2].cols(), 6);
    ASSERT_EQ(jacs[3].cols(), 9);

    auto check = [&](int var_idx, int var_dim, Eigen::MatrixXd &j_ana) {
        std::vector<const void *> p = params;
        // 数值微分用的变量副本
        Pose3D ti = Ti, tj = Tj;
        SpeedBias si = Si, sj = Sj;
        Pose3D ti0 = Ti, tj0 = Tj;
        SpeedBias si0 = Si, sj0 = Sj;

        if (var_idx == 0) p[0] = &ti;
        if (var_idx == 1) p[1] = &si;
        if (var_idx == 2) p[2] = &tj;
        if (var_idx == 3) p[3] = &sj;

        auto f = [&](Eigen::VectorXd &r) {
            std::vector<Eigen::MatrixXd> tmp;
            factor.evaluate(p, r, tmp);
        };
        Eigen::MatrixXd jnum;
        if (var_idx == 0)
        {
            auto plus = [&](const Eigen::VectorXd &d) {
                Eigen::Matrix<double, 6, 1> dd = d;
                ti = ti.boxPlus(dd);
            };
            auto restore = [&]() { ti = ti0; };
            jnum = numericJacobian(f, 15, var_dim, plus, restore, 1e-6);
        }
        else if (var_idx == 1)
        {
            auto plus = [&](const Eigen::VectorXd &d) {
                Eigen::Matrix<double, 9, 1> dd = d;
                si.boxPlus(dd);
            };
            auto restore = [&]() { si = si0; };
            jnum = numericJacobian(f, 15, var_dim, plus, restore, 1e-6);
        }
        else if (var_idx == 2)
        {
            auto plus = [&](const Eigen::VectorXd &d) {
                Eigen::Matrix<double, 6, 1> dd = d;
                tj = tj.boxPlus(dd);
            };
            auto restore = [&]() { tj = tj0; };
            jnum = numericJacobian(f, 15, var_dim, plus, restore, 1e-6);
        }
        else
        {
            auto plus = [&](const Eigen::VectorXd &d) {
                Eigen::Matrix<double, 9, 1> dd = d;
                sj.boxPlus(dd);
            };
            auto restore = [&]() { sj = sj0; };
            jnum = numericJacobian(f, 15, var_dim, plus, restore, 1e-6);
        }
        ASSERT_NEAR((jnum - j_ana).norm(), 0.0, 1e-4 * (1.0 + j_ana.norm()));
    };

    check(0, 6, jacs[0]);
    check(1, 9, jacs[1]);
    check(2, 6, jacs[2]);
    check(3, 9, jacs[3]);
}

TEST(ImuFactor, ZeroResidualAtTrueStates)
{
    const int n = 30;
    const double dt = 0.01;
    const auto motion = MakeMotion(n, dt);

    ImuNoiseParam noise;
    noise.m_acc_n = noise.m_gyr_n = noise.m_acc_w = noise.m_gyr_w = 0.0;
    const Vec3 ba = Vec3::Zero();
    const Vec3 bg = Vec3::Zero();
    const Vec3 gravity(0.0, 0.0, 9.81);

    ImuPreintegration pre(motion[0].first, motion[0].second, ba, bg, noise);
    for (int i = 1; i < n; ++i) pre.pushBack(dt, motion[i].first, motion[i].second);

    ImuFactor factor(&pre, gravity, pre.sqrtInformation());  // 零噪声 -> 单位 sqrt_info

    const Pose3D Ti(Eigen::Quaterniond(Eigen::AngleAxisd(0.2, Vec3(0, 0, 1).normalized())),
                    Point3D(0.1, 0.2, 0.3));
    const SpeedBias Si(Vec3(0.5, -0.2, 0.1), ba, bg);

    const double T = pre.sumDt();
    const Pose3D Tj(Ti.q() * pre.deltaQ(), Point3D(Ti.t() + Si.m_v * T - 0.5 * gravity * T * T + Ti.R() * pre.deltaP()));
    const SpeedBias Sj(Si.m_v - gravity * T + Ti.R() * pre.deltaV(), ba, bg);

    Eigen::VectorXd res;
    std::vector<Eigen::MatrixXd> jacs;
    ASSERT_TRUE(factor.evaluate({&Ti, &Si, &Tj, &Sj}, res, jacs));
    ASSERT_NEAR(res.norm(), 0.0, 1e-10);
}
