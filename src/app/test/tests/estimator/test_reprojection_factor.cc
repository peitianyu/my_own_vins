#include "app/test/core/gtest.h"

#include "module/camera/mei.h"
#include "module/camera/pinhole_radtan.h"
#include "module/estimator/factor/reprojection_factor.h"
#include "module/optimizer/optimizer.h"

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

MeiParam MakeMeiParam()
{
    MeiParam p;
    p.m_xi = 3.6313355285286337;
    p.m_k1 = 1.1757726639872075;
    p.m_k2 = 15.491281051140213;
    p.m_p1 = -8.1237172954550494e-4;
    p.m_p2 = 6.7297684030310243e-4;
    p.m_fx = 2138.7619122017772;
    p.m_fy = 2131.5886210259278;
    p.m_cx = 361.19856633263799;
    p.m_cy = 248.27644773395667;
    return p;
}

void CheckJacobianForCamera(const CameraModel &cam)
{
    const Pose3D pose(Eigen::Quaterniond(Eigen::AngleAxisd(0.4, Vec3(0.2, -0.5, 0.8).normalized())),
                      Point3D(1.2, -0.7, 0.5));
    const Point3D pw(2.0, -0.5, 3.5);
    const Vec2 obs(300.0, 220.0);

    ReprojectionFactor factor(&cam, obs);

    Eigen::VectorXd res;
    std::vector<Eigen::MatrixXd> jacs;
    std::vector<const void *> params = {&pose, &pw};
    ASSERT_TRUE(factor.evaluate(params, res, jacs));
    ASSERT_EQ(res.size(), 2);
    ASSERT_EQ(jacs.size(), 2u);
    ASSERT_EQ(jacs[0].rows(), 2);
    ASSERT_EQ(jacs[0].cols(), 6);
    ASSERT_EQ(jacs[1].rows(), 2);
    ASSERT_EQ(jacs[1].cols(), 3);

    // 数值雅可比：pose
    {
        Pose3D p = pose;
        const Pose3D base = pose;
        auto f = [&](Eigen::VectorXd &r) {
            std::vector<Eigen::MatrixXd> tmp;
            factor.evaluate({&p, &pw}, r, tmp);
        };
        auto plus = [&](const Eigen::VectorXd &d) {
            Eigen::Matrix<double, 6, 1> dd = d;
            p = p.boxPlus(dd);
        };
        auto restore = [&]() { p = base; };
        const Eigen::MatrixXd jnum = numericJacobian(f, 2, 6, plus, restore, 1e-6);
        ASSERT_NEAR((jnum - jacs[0]).norm(), 0.0, 1e-4 * (1.0 + jacs[0].norm()));
    }
    // 数值雅可比：point
    {
        Point3D pt = pw;
        const Point3D base = pw;
        auto f = [&](Eigen::VectorXd &r) {
            std::vector<Eigen::MatrixXd> tmp;
            factor.evaluate({&pose, &pt}, r, tmp);
        };
        auto plus = [&](const Eigen::VectorXd &d) { pt = Point3D(pt.vec() + Vec3(d)); };
        auto restore = [&]() { pt = base; };
        const Eigen::MatrixXd jnum = numericJacobian(f, 2, 3, plus, restore, 1e-6);
        ASSERT_NEAR((jnum - jacs[1]).norm(), 0.0, 1e-4 * (1.0 + jacs[1].norm()));
    }
}

}  // namespace

TEST(ReprojectionFactor, ResidualAndJacobianPinhole)
{
    const PinholeRadtan cam(MakePinholeParam(), 752, 480);
    CheckJacobianForCamera(cam);
}

TEST(ReprojectionFactor, ResidualAndJacobianMei)
{
    const Mei cam(MakeMeiParam(), 752, 480);
    CheckJacobianForCamera(cam);
}

TEST(ReprojectionFactor, ResidualValue)
{
    const PinholeRadtan cam(MakePinholeParam(), 752, 480);
    const Pose3D pose(Eigen::Quaterniond::Identity(), Point3D(0.0, 0.0, 0.0));
    const Point3D pw(0.5, -0.25, 2.0);
    Vec2 expect;
    ASSERT_TRUE(cam.spaceToPlane(Vec3(pw.vec()), expect));

    ReprojectionFactor factor(&cam, Vec2(100.0, 200.0));
    Eigen::VectorXd res;
    std::vector<Eigen::MatrixXd> jacs;
    ASSERT_TRUE(factor.evaluate({&pose, &pw}, res, jacs));
    ASSERT_NEAR(res.x(), expect.x() - 100.0, 1e-12);
    ASSERT_NEAR(res.y(), expect.y() - 200.0, 1e-12);
}

TEST(ReprojectionFactor, PointBehindCameraFails)
{
    const PinholeRadtan cam(MakePinholeParam(), 752, 480);
    const Pose3D pose;
    const Point3D pw(0.1, 0.2, -2.0);  // 相机后方（相机朝 +z）
    ReprojectionFactor factor(&cam, Vec2(300.0, 200.0));
    Eigen::VectorXd res;
    std::vector<Eigen::MatrixXd> jacs;
    ASSERT_FALSE(factor.evaluate({&pose, &pw}, res, jacs));
}
