#include "app/test/core/gtest.h"

#include "module/camera/mei.h"
#include "module/camera/pinhole_radtan.h"

#include <random>

using namespace vins;

namespace {

// 确定性伪随机数
double Uniform(std::mt19937 &gen, double lo, double hi)
{
    std::uniform_real_distribution<double> dist(lo, hi);
    return dist(gen);
}

}  // namespace

TEST(CameraPinhole, NoDistortionProjection)
{
    PinholeRadtanParam p;
    p.m_fx = 500.0;
    p.m_fy = 480.0;
    p.m_cx = 320.0;
    p.m_cy = 240.0;
    const PinholeRadtan cam(p, 640, 480);

    Vec2 uv;
    ASSERT_TRUE(cam.spaceToPlane(Vec3(0.5, -0.25, 2.0), uv));
    ASSERT_NEAR(uv.x(), 500.0 * 0.25 + 320.0, 1e-9);
    ASSERT_NEAR(uv.y(), 480.0 * (-0.125) + 240.0, 1e-9);

    // 主点射线为 (0,0,1)
    Vec3 ray;
    ASSERT_TRUE(cam.liftProjective(Vec2(320.0, 240.0), ray));
    ASSERT_NEAR(ray.x(), 0.0, 1e-12);
    ASSERT_NEAR(ray.y(), 0.0, 1e-12);
    ASSERT_NEAR(ray.z(), 1.0, 1e-12);

    // 像素 -> 射线 -> 归一化坐标
    ASSERT_TRUE(cam.liftProjective(uv, ray));
    ASSERT_NEAR(ray.x() / ray.z(), 0.25, 1e-9);
    ASSERT_NEAR(ray.y() / ray.z(), -0.125, 1e-9);

    // 相机后方 / 光心返回失败
    ASSERT_FALSE(cam.spaceToPlane(Vec3(0.1, 0.2, -1.0), uv));
    ASSERT_FALSE(cam.spaceToPlane(Vec3(0.0, 0.0, 0.0), uv));
}

TEST(CameraPinhole, NoDistortionRoundTrip)
{
    PinholeRadtanParam p;
    p.m_fx = 500.0;
    p.m_fy = 480.0;
    p.m_cx = 320.0;
    p.m_cy = 240.0;
    const PinholeRadtan cam(p, 640, 480);

    std::mt19937 gen(42);
    double max_err = 0.0;
    for (int i = 0; i < 200; ++i)
    {
        const Vec2 uv(Uniform(gen, 0.0, 639.0), Uniform(gen, 0.0, 479.0));
        Vec3 ray;
        ASSERT_TRUE(cam.liftProjective(uv, ray));
        Vec2 uv2;
        ASSERT_TRUE(cam.spaceToPlane(ray, uv2));
        max_err = std::max(max_err, (uv - uv2).norm());
    }
    ASSERT_NEAR(max_err, 0.0, 1e-9);
}

TEST(CameraPinhole, DistortionRoundTrip)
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
    p.m_k3 = 0.0;
    const PinholeRadtan cam(p, 752, 480);

    std::mt19937 gen(7);
    double max_err = 0.0;
    for (int i = 0; i < 200; ++i)
    {
        const Vec2 uv(Uniform(gen, 0.0, 751.0), Uniform(gen, 0.0, 479.0));
        Vec3 ray;
        ASSERT_TRUE(cam.liftProjective(uv, ray));
        Vec2 uv2;
        ASSERT_TRUE(cam.spaceToPlane(ray, uv2));
        max_err = std::max(max_err, (uv - uv2).norm());
    }
    ASSERT_NEAR(max_err, 0.0, 1e-6);

    // 3D 点 -> 像素 -> 射线，射线方向应与原点一致
    for (int i = 0; i < 50; ++i)
    {
        const Vec3 P(Uniform(gen, -3.0, 3.0), Uniform(gen, -3.0, 3.0), Uniform(gen, 1.0, 5.0));
        Vec2 uv;
        ASSERT_TRUE(cam.spaceToPlane(P, uv));
        Vec3 ray;
        ASSERT_TRUE(cam.liftProjective(uv, ray));
        const Vec3 diff = ray.normalized() - P.normalized();
        ASSERT_NEAR(diff.norm(), 0.0, 1e-6);
    }
}

TEST(CameraMei, ZeroXiEqualsPinhole)
{
    MeiParam p;
    p.m_xi = 0.0;
    p.m_fx = 500.0;
    p.m_fy = 480.0;
    p.m_cx = 320.0;
    p.m_cy = 240.0;
    const Mei mei(p, 640, 480);

    Vec2 uv;
    ASSERT_TRUE(mei.spaceToPlane(Vec3(0.5, -0.25, 2.0), uv));
    ASSERT_NEAR(uv.x(), 500.0 * 0.25 + 320.0, 1e-9);
    ASSERT_NEAR(uv.y(), 480.0 * (-0.125) + 240.0, 1e-9);

    Vec3 ray;
    ASSERT_TRUE(mei.liftProjective(Vec2(320.0, 240.0), ray));
    ASSERT_NEAR(ray.x(), 0.0, 1e-12);
    ASSERT_NEAR(ray.y(), 0.0, 1e-12);
    ASSERT_NEAR(ray.z(), 1.0, 1e-12);

    std::mt19937 gen(11);
    double max_err = 0.0;
    for (int i = 0; i < 200; ++i)
    {
        const Vec2 px(Uniform(gen, 0.0, 639.0), Uniform(gen, 0.0, 479.0));
        Vec3 r;
        ASSERT_TRUE(mei.liftProjective(px, r));
        Vec2 px2;
        ASSERT_TRUE(mei.spaceToPlane(r, px2));
        max_err = std::max(max_err, (px - px2).norm());
    }
    ASSERT_NEAR(max_err, 0.0, 1e-9);
}

TEST(CameraMei, ProjectionCenterAndBehind)
{
    MeiParam p;
    p.m_xi = 0.5;
    p.m_fx = 500.0;
    p.m_fy = 500.0;
    p.m_cx = 320.0;
    p.m_cy = 240.0;
    const Mei mei(p, 640, 480);

    // 主点像素 -> 射线 -> 投回主点
    Vec3 ray;
    ASSERT_TRUE(mei.liftProjective(Vec2(320.0, 240.0), ray));
    ASSERT_NEAR(ray.x(), 0.0, 1e-12);
    ASSERT_NEAR(ray.y(), 0.0, 1e-12);
    ASSERT_TRUE(ray.z() > 0.0);

    // 光轴上的前方点投影到主点
    Vec2 uv;
    ASSERT_TRUE(mei.spaceToPlane(Vec3(0.0, 0.0, 2.0), uv));
    ASSERT_NEAR(uv.x(), 320.0, 1e-9);
    ASSERT_NEAR(uv.y(), 240.0, 1e-9);

    // xi=0.5 时，沿光轴负方向 1m 的点落在镜像点之后 -> 无法投影
    ASSERT_FALSE(mei.spaceToPlane(Vec3(0.0, 0.0, -1.0), uv));
    ASSERT_FALSE(mei.spaceToPlane(Vec3(0.0, 0.0, 0.0), uv));
}

TEST(CameraMei, EuRoCParamsRoundTrip)
{
    // EuRoC cam0_mei.yaml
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
    const Mei mei(p, 752, 480);

    std::mt19937 gen(2024);
    double max_err = 0.0;
    for (int i = 0; i < 500; ++i)
    {
        const Vec2 uv(Uniform(gen, 0.0, 751.0), Uniform(gen, 0.0, 479.0));
        Vec3 ray;
        ASSERT_TRUE(mei.liftProjective(uv, ray));
        Vec2 uv2;
        ASSERT_TRUE(mei.spaceToPlane(ray, uv2));
        max_err = std::max(max_err, (uv - uv2).norm());
    }
    ASSERT_NEAR(max_err, 0.0, 1e-4);

    // 主点、图像四角
    const Vec2 corners[] = {Vec2(0, 0), Vec2(751, 0), Vec2(0, 479), Vec2(751, 479),
                            Vec2(p.m_cx, p.m_cy)};
    for (const auto &uv : corners)
    {
        Vec3 ray;
        ASSERT_TRUE(mei.liftProjective(uv, ray));
        Vec2 uv2;
        ASSERT_TRUE(mei.spaceToPlane(ray, uv2));
        ASSERT_NEAR((uv - uv2).norm(), 0.0, 1e-3);
    }

    // 3D 点 -> 像素 -> 射线，方向一致
    for (int i = 0; i < 100; ++i)
    {
        const Vec3 P(Uniform(gen, -2.0, 2.0), Uniform(gen, -2.0, 2.0), Uniform(gen, 1.0, 4.0));
        Vec2 uv;
        ASSERT_TRUE(mei.spaceToPlane(P, uv));
        if (uv.x() < 0 || uv.x() > 752 || uv.y() < 0 || uv.y() > 480)
            continue;
        Vec3 ray;
        ASSERT_TRUE(mei.liftProjective(uv, ray));
        // 射线应为单位化方向的正比例（camodocal 约定下可能差一个正比例因子）
        const double cos_angle = ray.normalized().dot(P.normalized());
        ASSERT_NEAR(cos_angle, 1.0, 1e-5);
    }
}

TEST(CameraPinhole, ProjectionJacobian)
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
    const PinholeRadtan cam(p, 752, 480);

    std::mt19937 gen(3);
    for (int i = 0; i < 30; ++i)
    {
        const Vec3 P(Uniform(gen, -2.0, 2.0), Uniform(gen, -2.0, 2.0), Uniform(gen, 1.0, 4.0));
        Vec2 uv;
        Eigen::Matrix<double, 2, 3> J;
        if (!cam.spaceToPlaneJacobian(P, uv, J))
        {
            continue;
        }
        Eigen::Matrix<double, 2, 3> Jnum;
        const double eps = 1e-6;
        for (int k = 0; k < 3; ++k)
        {
            Vec3 Pp = P, Pm = P;
            Pp(k) += eps;
            Pm(k) -= eps;
            Vec2 uvp, uvm;
            cam.spaceToPlane(Pp, uvp);
            cam.spaceToPlane(Pm, uvm);
            Jnum.col(k) = (uvp - uvm) / (2.0 * eps);
        }
        ASSERT_NEAR((J - Jnum).norm(), 0.0, 1e-4 * (1.0 + J.norm()));
    }
}

TEST(CameraMei, ProjectionJacobian)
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
    const Mei cam(p, 752, 480);

    std::mt19937 gen(5);
    for (int i = 0; i < 30; ++i)
    {
        const Vec3 P(Uniform(gen, -2.0, 2.0), Uniform(gen, -2.0, 2.0), Uniform(gen, 0.5, 3.0));
        Vec2 uv;
        Eigen::Matrix<double, 2, 3> J;
        if (!cam.spaceToPlaneJacobian(P, uv, J))
        {
            continue;
        }
        Eigen::Matrix<double, 2, 3> Jnum;
        const double eps = 1e-6;
        for (int k = 0; k < 3; ++k)
        {
            Vec3 Pp = P, Pm = P;
            Pp(k) += eps;
            Pm(k) -= eps;
            Vec2 uvp, uvm;
            cam.spaceToPlane(Pp, uvp);
            cam.spaceToPlane(Pm, uvm);
            Jnum.col(k) = (uvp - uvm) / (2.0 * eps);
        }
        ASSERT_NEAR((J - Jnum).norm(), 0.0, 1e-4 * (1.0 + J.norm()));
    }
}
