#include "app/test/core/gtest.h"

#include "module/camera/pinhole_radtan.h"
#include "module/estimator/factor/reprojection_factor.h"
#include "module/optimizer/optimizer.h"

#include <random>

using namespace vins;

namespace {

// 线性残差块：r = x - target（x 为 Vec3 变量）
class VecLinearResidual : public ResidualBlock {
  public:
    explicit VecLinearResidual(const Vec3 &target) : m_target(target) {}
    int numResiduals() const override { return 3; }
    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override
    {
        const Vec3 &x = *static_cast<const Vec3 *>(params[0]);
        residuals = x - m_target;
        jacobians.assign(1, Eigen::MatrixXd(Mat3::Identity()));
        return true;
    }

  private:
    Vec3 m_target;
};

// 标量残差块：r = x - target（x 为 double 变量）
class ScalarResidual : public ResidualBlock {
  public:
    explicit ScalarResidual(double target) : m_target(target) {}
    int numResiduals() const override { return 1; }
    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override
    {
        const double &x = *static_cast<const double *>(params[0]);
        residuals.resize(1);
        residuals(0) = x - m_target;
        jacobians.assign(1, Eigen::MatrixXd(1, 1));
        jacobians[0](0, 0) = 1.0;
        return true;
    }

  private:
    double m_target;
};

// 位姿误差残差：r = pose.boxMinus(target)（残差小处雅可比 ≈ I6）
class PoseErrorResidual : public ResidualBlock {
  public:
    explicit PoseErrorResidual(const Pose3D &target) : m_target(target) {}
    int numResiduals() const override { return 6; }
    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override
    {
        const Pose3D &pose = *static_cast<const Pose3D *>(params[0]);
        residuals = pose.boxMinus(m_target);
        jacobians.assign(1, Eigen::MatrixXd(Eigen::Matrix<double, 6, 6>::Identity()));
        return true;
    }

  private:
    Pose3D m_target;
};

}  // namespace

TEST(Optimizer, VecQuadraticConverges)
{
    Vec3 x(0.0, 0.0, 0.0);
    const Vec3 target(1.5, -2.0, 0.7);

    Optimizer opt;
    const int id = opt.addVariable<Vec3>(&x, 3, [](Vec3 *v, const Eigen::VectorXd &d) { *v += d; });
    VecLinearResidual res(target);
    opt.addResidualBlock(&res, {id});

    const auto s = opt.solve(20, 1e-3);
    ASSERT_TRUE(s.converged);
    ASSERT_NEAR((x - target).norm(), 0.0, 1e-8);
    ASSERT_NEAR(s.final_cost, 0.0, 1e-14);
    ASSERT_LT(s.final_cost, s.initial_cost);
}

TEST(Optimizer, PoseFromReprojection)
{
    PinholeRadtanParam pp;
    pp.m_fx = 458.654;
    pp.m_fy = 457.296;
    pp.m_cx = 367.215;
    pp.m_cy = 248.375;
    pp.m_k1 = -0.283408;
    pp.m_k2 = 0.073959;
    pp.m_p1 = 0.00019359;
    pp.m_p2 = 1.761871e-05;
    const PinholeRadtan cam(pp, 752, 480);

    const Pose3D T_true(Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Vec3(0.1, 0.2, 0.9).normalized())),
                        Point3D(1.0, -0.5, 0.2));

    // 相机前方的若干 3D 点（世界系）
    const std::vector<Point3D> points = {
        Point3D(0.5, 0.2, 2.5), Point3D(1.2, -0.4, 3.0), Point3D(-0.3, 0.6, 2.8),
        Point3D(0.8, 0.9, 3.5), Point3D(1.5, 0.1, 2.2), Point3D(0.1, -0.8, 4.0),
    };

    // 生成观测
    std::vector<Vec2> obs(points.size());
    for (size_t i = 0; i < points.size(); ++i)
    {
        const Vec3 pc = T_true.R().transpose() * (points[i].vec() - T_true.t());
        ASSERT_TRUE(cam.spaceToPlane(pc, obs[i]));
    }

    // 初始位姿带扰动
    Pose3D pose = T_true;
    Eigen::Matrix<double, 6, 1> delta;
    delta << 0.15, -0.1, 0.08, 0.03, -0.05, 0.04;
    pose = pose.boxPlus(delta);

    Optimizer opt;
    const int id_pose = opt.addVariable<Pose3D>(
        &pose, 6, [](Pose3D *p, const Eigen::VectorXd &d) {
            Eigen::Matrix<double, 6, 1> dd = d;
            *p = p->boxPlus(dd);
        });

    std::vector<Point3D> pts_mut = points;
    std::vector<ReprojectionFactor> factors;
    factors.reserve(points.size());
    for (size_t i = 0; i < points.size(); ++i)
    {
        const int id_pt = opt.addVariable<Point3D>(
            &pts_mut[i], 3, [](Point3D *p, const Eigen::VectorXd &d) { *p = Point3D(p->vec() + Vec3(d)); });
        opt.fixVariable(id_pt);
        factors.emplace_back(&cam, obs[i]);
        opt.addResidualBlock(&factors.back(), {id_pose, id_pt}, 0.0);
    }

    const auto s = opt.solve(30, 1e-3);
    ASSERT_TRUE(s.converged);
    ASSERT_LT(s.final_cost, 1e-10);
    ASSERT_NEAR((pose.t() - T_true.t()).norm(), 0.0, 1e-5);
    const double rot_err = 2.0 * (pose.q().inverse() * T_true.q()).vec().norm();
    ASSERT_NEAR(rot_err, 0.0, 1e-5);
}

TEST(Optimizer, HuberRejectsOutlier)
{
    // 真值 x = 1.0，观测 [1.0, 1.05, 0.95, 1.02, 0.98, 100.0(离群)]
    const std::vector<double> zs = {1.0, 1.05, 0.95, 1.02, 0.98, 100.0};

    auto solve = [&](double huber) {
        double x = 0.0;
        Optimizer opt;
        const int id = opt.addVariable<double>(&x, 1, [](double *v, const Eigen::VectorXd &d) { *v += d(0); });
        std::vector<ScalarResidual> blocks;
        blocks.reserve(zs.size());
        for (double z : zs)
        {
            blocks.emplace_back(z);
            opt.addResidualBlock(&blocks.back(), {id}, huber);
        }
        opt.solve(50, 1e-3);
        return x;
    };

    const double x_no_huber = solve(0.0);
    const double x_huber = solve(0.1);

    // 无鲁棒核会被离群点拉偏
    ASSERT_GT(std::abs(x_no_huber - 1.0), 5.0);
    // Huber 下应贴近内点均值 (~1.0)
    ASSERT_LT(std::abs(x_huber - 1.0), 0.05);
}

TEST(Optimizer, FixedVariableStaysConstant)
{
    Vec3 x(0.0, 0.0, 0.0);
    Vec3 fixed(5.0, 5.0, 5.0);
    Optimizer opt;
    const int id_x = opt.addVariable<Vec3>(&x, 3, [](Vec3 *v, const Eigen::VectorXd &d) { *v += d; });
    const int id_f = opt.addVariable<Vec3>(&fixed, 3, [](Vec3 *v, const Eigen::VectorXd &d) { *v += d; });
    opt.fixVariable(id_f);
    VecLinearResidual res(Vec3::Zero());
    opt.addResidualBlock(&res, {id_x});
    opt.addResidualBlock(&res, {id_f});
    opt.solve(20, 1e-3);
    ASSERT_NEAR((x - Vec3::Zero()).norm(), 0.0, 1e-8);
    ASSERT_NEAR((fixed - Vec3(5.0, 5.0, 5.0)).norm(), 0.0, 1e-12);
}

TEST(Optimizer, FixedSubspaceKeepsConstrainedDims)
{
    // Vec3 变量只固定 x 分量（U = I，nfix = 1）：y/z 收敛到目标，x 保持不变
    Vec3 x(0.0, 0.0, 0.0);
    const Vec3 target(1.0, 2.0, 3.0);

    Optimizer opt;
    const int id = opt.addVariable<Vec3>(&x, 3, [](Vec3 *v, const Eigen::VectorXd &d) { *v += d; });
    VecLinearResidual res(target);
    opt.addResidualBlock(&res, {id});
    opt.setFixedSubspace(id, Mat3::Identity(), 1);

    const auto s = opt.solve(20, 1e-3);
    ASSERT_TRUE(s.converged);
    ASSERT_NEAR(x.x(), 0.0, 1e-9);      // 固定方向不变
    ASSERT_NEAR(x.y(), target.y(), 1e-7);  // 自由方向收敛
    ASSERT_NEAR(x.z(), target.z(), 1e-7);
}

TEST(Optimizer, FixedSubspacePoseKeepsTranslationAndYawAllowsRollPitch)
{
    // Pose3D：固定平移 3 + 世界偏航 1（同 VioLogic 的做法），允许 roll/pitch 自由
    Pose3D pose;  // identity
    const Pose3D target(Eigen::Quaterniond(Eigen::AngleAxisd(0.05, Vec3::UnitX())),
                         Point3D(1.0, 2.0, 3.0));

    Eigen::Matrix<double, 4, 6> C;
    C.setZero();
    C(0, 0) = 1.0;
    C(1, 1) = 1.0;
    C(2, 2) = 1.0;
    C(3, 5) = 1.0;  // 初始 R=I 时体坐标系的世界偏航轴 = e_z
    Eigen::HouseholderQR<Eigen::Matrix<double, 6, 4>> qr(C.transpose());
    const Eigen::MatrixXd U = qr.householderQ();

    Optimizer opt;
    const int id = opt.addVariable<Pose3D>(&pose, 6, [](Pose3D *p, const Eigen::VectorXd &d) {
        Eigen::Matrix<double, 6, 1> dd = d;
        *p = p->boxPlus(dd);
    });
    PoseErrorResidual res(target);
    opt.addResidualBlock(&res, {id});
    opt.setFixedSubspace(id, U, 4);

    const auto s = opt.solve(30, 1e-3);
    ASSERT_LT(s.final_cost, s.initial_cost);
    // 平移被固定
    ASSERT_NEAR(pose.t().norm(), 0.0, 1e-8);
    // roll 收敛到目标（自由方向）
    ASSERT_NEAR((pose.R() - target.R()).norm(), 0.0, 1e-4);
    // 偏航保持 0（固定方向）
    const double yaw = std::atan2(pose.R()(1, 0), pose.R()(0, 0));
    ASSERT_NEAR(yaw, 0.0, 1e-4);
}
