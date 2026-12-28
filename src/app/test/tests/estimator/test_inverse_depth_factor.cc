#include "app/test/core/gtest.h"

#include "module/camera/pinhole_radtan.h"
#include "module/estimator/factor/inverse_depth_factor.h"
#include "module/optimizer/optimizer.h"

#include <random>

using namespace vins;

namespace {

PinholeRadtanParam MakePinholeParam()
{
    PinholeRadtanParam p;
    p.m_fx = 458.654;
    p.m_fy = 457.296;
    p.m_cx = 367.215;
    p.m_cy = 248.375;
    p.m_k1 = -0.283408;
    p.m_k2 = 0.073959;
    p.m_p1 = 0.00019359;
    p.m_p2 = 1.761871e-05;
    return p;
}

}  // namespace

TEST(InverseDepthFactor, ResidualAndJacobianMatchesNumeric)
{
    const PinholeRadtan cam0(MakePinholeParam(), 752, 480);
    const PinholeRadtan cam1(MakePinholeParam(), 752, 480);
    const Pose3D T_b_c0(Eigen::Quaterniond::Identity(), Point3D(-0.02, -0.065, 0.01));  // ~EuRoC 外参量级
    const Pose3D T_b_c1(Eigen::Quaterniond::Identity(), Point3D(0.09, 0.045, 0.007));

    const Pose3D Ti(Eigen::Quaterniond(Eigen::AngleAxisd(0.2, Vec3(0.1, 0.8, 0.4).normalized())),
                    Point3D(0.5, -0.3, 0.1));
    const Pose3D Tj(Eigen::Quaterniond(Eigen::AngleAxisd(0.35, Vec3(-0.2, 0.6, 0.7).normalized())),
                    Point3D(0.62, -0.25, 0.12));

    const Vec3 host_h(0.15, -0.08, 1.0);
    const double rho = 0.4;  // 深度 2.5m

    // 由 host 观测反推 3D 点，再投影到 j 帧（左右目）得到观测
    const Vec3 P_b_i = T_b_c0.R() * (host_h / rho) + T_b_c0.t();
    const Vec3 P_w = Ti.R() * P_b_i + Ti.t();

    for (int cam_idx = 0; cam_idx < 2; ++cam_idx)
    {
        const Pose3D &T_b_c_obs = (cam_idx == 0) ? T_b_c0 : T_b_c1;
        const CameraModel &cam_obs = (cam_idx == 0) ? static_cast<const CameraModel &>(cam0)
                                                    : static_cast<const CameraModel &>(cam1);
        const Pose3D T_w_cj = Tj * T_b_c_obs;
        const Vec3 P_c = T_w_cj.R().transpose() * (P_w - T_w_cj.t());
        Vec2 obs_uv;
        ASSERT_TRUE(cam_obs.spaceToPlane(P_c, obs_uv));

        InverseDepthFactor factor(&cam_obs, T_b_c0, T_b_c_obs, host_h, obs_uv, 1.5);

        Pose3D pi = Ti, pj = Tj;
        double r = rho;
        Eigen::VectorXd res;
        std::vector<Eigen::MatrixXd> jacs;
        ASSERT_TRUE(factor.evaluate({&pi, &pj, &r}, res, jacs));
        ASSERT_EQ(res.size(), 2);
        ASSERT_NEAR(res.norm(), 0.0, 1e-9);  // 真值处残差为 0

        // ---- 数值雅可比：pose_i ----
        {
            Pose3D p = Ti;
            const Pose3D base = Ti;
            auto f = [&](Eigen::VectorXd &out) {
                std::vector<Eigen::MatrixXd> tmp;
                factor.evaluate({&p, &pj, &r}, out, tmp);
            };
            auto plus = [&](const Eigen::VectorXd &d) {
                Eigen::Matrix<double, 6, 1> dd = d;
                p = p.boxPlus(dd);
            };
            auto restore = [&]() { p = base; };
            const Eigen::MatrixXd jnum = numericJacobian(f, 2, 6, plus, restore, 1e-6);
            ASSERT_NEAR((jnum - jacs[0]).norm(), 0.0, 1e-4 * (1.0 + jacs[0].norm()));
        }
        // ---- pose_j ----
        {
            Pose3D p = Tj;
            const Pose3D base = Tj;
            auto f = [&](Eigen::VectorXd &out) {
                std::vector<Eigen::MatrixXd> tmp;
                factor.evaluate({&pi, &p, &r}, out, tmp);
            };
            auto plus = [&](const Eigen::VectorXd &d) {
                Eigen::Matrix<double, 6, 1> dd = d;
                p = p.boxPlus(dd);
            };
            auto restore = [&]() { p = base; };
            const Eigen::MatrixXd jnum = numericJacobian(f, 2, 6, plus, restore, 1e-6);
            ASSERT_NEAR((jnum - jacs[1]).norm(), 0.0, 1e-4 * (1.0 + jacs[1].norm()));
        }
        // ---- rho ----
        {
            double rr = rho;
            const double base = rho;
            auto f = [&](Eigen::VectorXd &out) {
                std::vector<Eigen::MatrixXd> tmp;
                factor.evaluate({&pi, &pj, &rr}, out, tmp);
            };
            auto plus = [&](const Eigen::VectorXd &d) { rr += d(0); };
            auto restore = [&]() { rr = base; };
            const Eigen::MatrixXd jnum = numericJacobian(f, 2, 1, plus, restore, 1e-6);
            ASSERT_NEAR((jnum - jacs[2]).norm(), 0.0, 1e-4 * (1.0 + jacs[2].norm()));
        }
    }
}

TEST(InverseDepthFactor, InvalidDepthFails)
{
    const PinholeRadtan cam0(MakePinholeParam(), 752, 480);
    const Pose3D T_b_c0;
    const Pose3D Ti, Tj;
    InverseDepthFactor factor(&cam0, T_b_c0, T_b_c0, Vec3(0.1, 0.1, 1.0), Vec2(300, 200));
    Pose3D p = Ti, q = Tj;
    double rho = 0.0;  // 非法逆深度
    Eigen::VectorXd res;
    std::vector<Eigen::MatrixXd> jacs;
    ASSERT_FALSE(factor.evaluate({&p, &q, &rho}, res, jacs));
}
