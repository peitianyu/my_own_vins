#include "app/test/core/gtest.h"

#include "module/preintegration/imu_preintegration.h"

#include <cmath>
#include <random>

using namespace vins;

namespace {

// 生成一段带旋转/加速度变化的合成 IMU 序列
std::vector<std::pair<Vec3, Vec3>> MakeMotion(int n, double dt, uint32_t seed = 123)
{
    std::mt19937 gen(seed);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    std::vector<std::pair<Vec3, Vec3>> out;
    out.reserve(n);
    for (int i = 0; i < n; ++i)
    {
        const double t = i * dt;
        const Vec3 gyr(0.1 * std::sin(0.7 * t) + 0.02 * dist(gen),
                       0.2 * std::cos(0.3 * t) + 0.02 * dist(gen),
                       0.05 + 0.05 * std::sin(t));
        const Vec3 acc(0.5 * std::sin(0.5 * t) + 0.05 * dist(gen),
                       -0.2 * std::cos(0.4 * t) + 0.05 * dist(gen),
                       9.8 + 0.1 * std::sin(0.2 * t) + 0.05 * dist(gen));
        out.emplace_back(acc, gyr);
    }
    return out;
}

}  // namespace

TEST(ImuPreintegration, ConstantAccZeroGyro)
{
    ImuNoiseParam noise;
    noise.m_acc_n = 0.0;
    noise.m_gyr_n = 0.0;
    noise.m_acc_w = 0.0;
    noise.m_gyr_w = 0.0;

    const double dt = 0.01;
    const Vec3 acc(0.0, 0.0, 1.0);
    const Vec3 gyr(0.0, 0.0, 0.0);
    ImuPreintegration pre(acc, gyr, Vec3::Zero(), Vec3::Zero(), noise);
    for (int i = 0; i < 100; ++i)
    {
        pre.pushBack(dt, acc, gyr);
    }
    ASSERT_NEAR(pre.sumDt(), 1.0, 1e-12);
    ASSERT_EQ(pre.numSamples(), 100);

    // 零角速度 -> 姿态不变
    ASSERT_NEAR((pre.deltaQ().toRotationMatrix() - Mat3::Identity()).norm(), 0.0, 1e-12);
    // 常加速度: dv = a t, dp = 0.5 a t^2
    ASSERT_NEAR((pre.deltaV() - acc * 1.0).norm(), 0.0, 1e-10);
    ASSERT_NEAR((pre.deltaP() - 0.5 * acc * 1.0).norm(), 0.0, 1e-10);
}

TEST(ImuPreintegration, ConstantGyroRotation)
{
    ImuNoiseParam noise;
    noise.m_acc_n = noise.m_gyr_n = noise.m_acc_w = noise.m_gyr_w = 0.0;

    const double dt = 0.005;
    const double wz = 0.5;
    const Vec3 acc(0.0, 0.0, 0.0);
    const Vec3 gyr(0.0, 0.0, wz);
    ImuPreintegration pre(acc, gyr, Vec3::Zero(), Vec3::Zero(), noise);
    for (int i = 0; i < 200; ++i) pre.pushBack(dt, acc, gyr);  // 1 s

    ASSERT_NEAR(pre.sumDt(), 1.0, 1e-12);
    const Eigen::Quaterniond expect(Eigen::AngleAxisd(wz * 1.0, Vec3::UnitZ()));
    ASSERT_NEAR(std::abs(std::abs(pre.deltaQ().dot(expect)) - 1.0), 0.0, 1e-6);
    ASSERT_NEAR((pre.deltaP()).norm(), 0.0, 1e-12);
    ASSERT_NEAR((pre.deltaV()).norm(), 0.0, 1e-12);
}

TEST(ImuPreintegration, EvaluateConsistency)
{
    const int n = 50;
    const double dt = 0.01;
    const auto motion = MakeMotion(n, dt);

    ImuNoiseParam noise;
    noise.m_acc_n = noise.m_gyr_n = noise.m_acc_w = noise.m_gyr_w = 0.0;

    const Vec3 ba(0.01, -0.02, 0.03);
    const Vec3 bg(0.001, -0.002, 0.003);
    const Vec3 gravity(0.0, 0.0, 9.81);

    ImuPreintegration pre(motion[0].first, motion[0].second, ba, bg, noise);
    for (int i = 1; i < n; ++i)
    {
        pre.pushBack(dt, motion[i].first, motion[i].second);
    }
    ASSERT_NEAR(pre.sumDt(), (n - 1) * dt, 1e-12);

    // 由预积分量构造一组与残差定义完全一致的状态
    const Eigen::Quaterniond Qi = expmap(Vec3(0.1, -0.2, 0.3));
    const Vec3 Pi(1.0, 2.0, 3.0);
    const Vec3 Vi(0.5, -0.3, 0.2);

    const double T = pre.sumDt();
    const Eigen::Quaterniond Qj = (Qi * pre.deltaQ()).normalized();
    const Vec3 Pj = Pi + Vi * T - 0.5 * gravity * T * T + Qi * pre.deltaP();
    const Vec3 Vj = Vi - gravity * T + Qi * pre.deltaV();

    const auto r = pre.evaluate(Pi, Qi, Vi, ba, bg, Pj, Qj, Vj, ba, bg, gravity);
    ASSERT_NEAR(r.norm(), 0.0, 1e-10);
}

TEST(ImuPreintegration, BiasJacobianFirstOrder)
{
    const int n = 50;
    const double dt = 0.01;
    const auto motion = MakeMotion(n, dt);

    ImuNoiseParam noise;
    noise.m_acc_n = noise.m_gyr_n = noise.m_acc_w = noise.m_gyr_w = 0.0;

    const Vec3 ba0(0.0, 0.0, 0.0);
    const Vec3 bg0(0.0, 0.0, 0.0);
    ImuPreintegration pre(motion[0].first, motion[0].second, ba0, bg0, noise);
    for (int i = 1; i < n; ++i) pre.pushBack(dt, motion[i].first, motion[i].second);

    const Vec3 dp0 = pre.deltaP();
    const Vec3 dv0 = pre.deltaV();
    const Eigen::Quaterniond dq0 = pre.deltaQ();

    // 小幅 bias 扰动：一阶修正应与重新积分一致（误差应为二阶量）
    const Vec3 dba(1e-5, -2e-5, 3e-5);
    const Vec3 dbg(-1e-5, 2e-5, -3e-5);

    Vec3 cdp, cdv;
    Eigen::Quaterniond cdq;
    pre.correctedDeltas(ba0 + dba, bg0 + dbg, cdp, cdq, cdv);

    pre.repropagate(ba0 + dba, bg0 + dbg);
    const Vec3 rdp = pre.deltaP();
    const Vec3 rdv = pre.deltaV();
    const Eigen::Quaterniond rdq = pre.deltaQ();

    ASSERT_NEAR((rdp - cdp).norm(), 0.0, 5e-6);
    ASSERT_NEAR((rdv - cdv).norm(), 0.0, 5e-6);
    ASSERT_NEAR(2.0 * (rdq.inverse() * cdq).vec().norm(), 0.0, 5e-6);

    // 修正量应当与 delta 本身有可观测差异（否则测试没意义）
    ASSERT_GT((cdp - dp0).norm() + (cdv - dv0).norm() + 2.0 * (dq0.inverse() * cdq).vec().norm(), 1e-9);
}

TEST(ImuPreintegration, CovarianceProperties)
{
    const int n = 100;
    const double dt = 0.01;
    const auto motion = MakeMotion(n, dt);

    ImuNoiseParam noise;  // 默认非零噪声
    ImuPreintegration pre(motion[0].first, motion[0].second, Vec3::Zero(), Vec3::Zero(), noise);

    double trace_prev = 0.0;
    for (int i = 1; i <= n; ++i)
    {
        pre.pushBack(dt, motion[i].first, motion[i].second);
        const auto &cov = pre.covariance();
        // 对称
        ASSERT_NEAR((cov - cov.transpose()).norm(), 0.0, 1e-14);
        // 对角线非负，迹递增
        const double trace = cov.trace();
        ASSERT_TRUE(trace >= trace_prev);
        trace_prev = trace;
    }
    // 协方差对角元素全为正（各类噪声都传播进去）
    for (int k = 0; k < ImuPreintegration::SIZE; ++k)
    {
        ASSERT_GT(pre.covariance()(k, k), 0.0);
    }
}

TEST(ImuPreintegration, RepropagateDeterminism)
{
    const int n = 40;
    const double dt = 0.01;
    const auto motion = MakeMotion(n, dt);
    const Vec3 ba(0.01, 0.02, -0.01);
    const Vec3 bg(0.001, -0.001, 0.002);

    ImuPreintegration a(motion[0].first, motion[0].second, ba, bg);
    for (int i = 1; i < n; ++i) a.pushBack(dt, motion[i].first, motion[i].second);

    ImuPreintegration b(motion[0].first, motion[0].second, ba, bg);
    for (int i = 1; i < n; ++i) b.pushBack(dt, motion[i].first, motion[i].second);

    // 同输入同 bias 结果逐位一致
    ASSERT_NEAR((a.deltaP() - b.deltaP()).norm(), 0.0, 0.0);
    ASSERT_NEAR((a.deltaV() - b.deltaV()).norm(), 0.0, 0.0);
    ASSERT_NEAR((a.covariance() - b.covariance()).norm(), 0.0, 0.0);
    ASSERT_NEAR((a.jacobian() - b.jacobian()).norm(), 0.0, 0.0);

    // repropagate 用同一个 bias 应得到相同结果
    const Vec3 dp = a.deltaP();
    const Vec3 dv = a.deltaV();
    const Eigen::Quaterniond dq = a.deltaQ();
    a.repropagate(ba, bg);
    ASSERT_NEAR((a.deltaP() - dp).norm(), 0.0, 1e-12);
    ASSERT_NEAR((a.deltaV() - dv).norm(), 0.0, 1e-12);
    ASSERT_NEAR(std::abs(std::abs(a.deltaQ().dot(dq)) - 1.0), 0.0, 1e-12);
}
