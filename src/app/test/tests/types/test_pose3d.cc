#include "app/test/core/gtest.h"
#include "types/pose3d.h"

#include <cmath>

using namespace vins;

TEST(Pose3D, IdentityAndBasic)
{
    const Pose3D id = Pose3D::Identity();
    ASSERT_NEAR((id.R() - Mat3::Identity()).norm(), 0.0, 1e-12);
    ASSERT_NEAR(id.t().norm(), 0.0, 1e-12);

    const Point3D p(1.0, 2.0, 3.0);
    const Point3D pw = id * p;
    ASSERT_NEAR((pw - p).norm(), 0.0, 1e-12);
}

TEST(Pose3D, TransformAndCompose)
{
    const Pose3D T1(Eigen::Quaterniond(Eigen::AngleAxisd(0.6, Vec3(0, 0, 1).normalized())),
                    Point3D(1.0, 2.0, 3.0));
    const Pose3D T2(Eigen::Quaterniond(Eigen::AngleAxisd(-0.4, Vec3(0, 1, 0).normalized())),
                    Point3D(-0.5, 0.25, 1.5));
    const Point3D p(0.3, -0.8, 2.0);

    // (T1 * T2) * p == T1 * (T2 * p)
    const Point3D a = (T1 * T2) * p;
    const Point3D b = T1 * (T2 * p);
    ASSERT_NEAR((a - b).norm(), 0.0, 1e-10);

    // 旋转矩阵路径一致
    const Point3D c = Point3D(T1.R() * (T2.R() * p.m_pt + T2.t()) + T1.t());
    ASSERT_NEAR((a - c).norm(), 0.0, 1e-10);
}

TEST(Pose3D, Inverse)
{
    const Pose3D T(Eigen::Quaterniond(Eigen::AngleAxisd(1.1, Vec3(1, 2, 3).normalized())),
                   Point3D(2.0, -1.0, 0.5));
    const Pose3D I = T * T.inverse();
    ASSERT_NEAR((I.R() - Mat3::Identity()).norm(), 0.0, 1e-10);
    ASSERT_NEAR(I.t().norm(), 0.0, 1e-10);

    const Pose3D I2 = T.inverse() * T;
    ASSERT_NEAR((I2.R() - Mat3::Identity()).norm(), 0.0, 1e-10);
    ASSERT_NEAR(I2.t().norm(), 0.0, 1e-10);

    const Point3D p(0.7, 1.3, -2.2);
    ASSERT_NEAR((T.inverse() * (T * p) - p).norm(), 0.0, 1e-10);
}

TEST(Pose3D, BoxPlusMinus)
{
    const Pose3D T(Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Vec3(0, 1, 0).normalized())),
                   Point3D(0.1, -0.2, 0.3));

    Eigen::Matrix<double, 6, 1> delta;
    delta << 0.05, -0.02, 0.03, 0.01, -0.04, 0.02;
    const Pose3D T2 = T.boxPlus(delta);

    const Eigen::Matrix<double, 6, 1> back = T2.boxMinus(T);
    ASSERT_NEAR((back - delta).norm(), 0.0, 1e-9);

    // boxPlus 的平移增量在 world 系直接相加
    ASSERT_NEAR((T2.t() - T.t() - delta.head<3>()).norm(), 0.0, 1e-12);

    // 零增量不变
    const Pose3D T3 = T.boxPlus(Eigen::Matrix<double, 6, 1>::Zero());
    ASSERT_NEAR((T3.R() - T.R()).norm(), 0.0, 1e-12);
    ASSERT_NEAR((T3.t() - T.t()).norm(), 0.0, 1e-12);
}

TEST(Pose3D, EqualityAndPrint)
{
    const Pose3D a(Eigen::Quaterniond(Eigen::AngleAxisd(0.2, Vec3(0, 0, 1).normalized())),
                   Point3D(1.0, 2.0, 3.0));
    const Pose3D b = a.boxPlus(Eigen::Matrix<double, 6, 1>::Zero());
    ASSERT_TRUE(a == b);
    ASSERT_FALSE(a != b);
    ASSERT_TRUE(!a.ToStr().empty());

    const TimedPose3D tp(12.5, a);
    ASSERT_NEAR(tp.m_time_stamp, 12.5, 1e-12);
    ASSERT_TRUE(!tp.ToStr().empty());
}
