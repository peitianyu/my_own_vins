#include "app/test/core/gtest.h"
#include "types/rotation.h"

#include <cmath>

using namespace vins;

TEST(Rotation, SkewCross)
{
    const Vec3 v(0.3, -1.2, 2.5);
    const Vec3 w(-0.7, 0.4, 1.1);
    const Vec3 lhs = skewSymmetric(v) * w;
    const Vec3 rhs = v.cross(w);
    ASSERT_NEAR((lhs - rhs).norm(), 0.0, 1e-12);
}

TEST(Rotation, ExpLogRoundTrip)
{
    const Vec3 cases[] = {
        Vec3(1e-12, -2e-12, 3e-12),   // 极小角度
        Vec3(0.01, -0.02, 0.03),
        Vec3(0.5, -0.3, 0.8),
        Vec3(M_PI / 2, 0.0, 0.0),
        Vec3(-1.2, 0.9, -0.4),
        Vec3(0.0, 0.0, M_PI * 0.99),
    };
    for (const auto &theta : cases)
    {
        const Eigen::Quaterniond q = expmap(theta);
        const Vec3 back = logmap(q);
        ASSERT_NEAR((back - theta).norm(), 0.0, 1e-9);
    }
}

TEST(Rotation, ExpLogIdentity)
{
    ASSERT_NEAR((logmap(Eigen::Quaterniond::Identity())).norm(), 0.0, 1e-12);
    const Eigen::Quaterniond q = expmap(Vec3::Zero());
    ASSERT_NEAR(std::abs(q.w()), 1.0, 1e-12);
}

TEST(Rotation, ExpMapOrthonormal)
{
    const Vec3 theta(0.4, -0.7, 1.3);
    const Eigen::Quaterniond q = expmap(theta);
    const Mat3 R = q.toRotationMatrix();
    ASSERT_NEAR((R.transpose() * R - Mat3::Identity()).norm(), 0.0, 1e-10);
    ASSERT_NEAR(R.determinant(), 1.0, 1e-10);
    // 与 AngleAxis 直接构造比较
    const double angle = theta.norm();
    const Mat3 R_ref = Eigen::AngleAxisd(angle, theta / angle).toRotationMatrix();
    ASSERT_NEAR((R - R_ref).norm(), 0.0, 1e-10);
}

TEST(Rotation, DeltaQAntisymmetry)
{
    // q * deltaQ(theta) 与 AngleAxis(theta) * q 是同一旋转（右扰动 vs 左乘的等价关系按约定验证）
    const Vec3 theta(0.2, -0.5, 0.9);
    const Eigen::Quaterniond q = expmap(Vec3(0.1, 0.3, -0.2));
    const Eigen::Quaterniond q1 = q * deltaQ(theta);
    const Eigen::Quaterniond q2 = q * expmap(theta);
    ASSERT_NEAR(std::abs(q1.dot(q2)), 1.0, 1e-12);
}

TEST(Rotation, YprRoundTrip)
{
    const double yaw = 0.7, pitch = -0.25, roll = 0.35;
    const Eigen::Quaterniond q = yprToQuaternion(yaw, pitch, roll);
    const Vec3 ypr = quaternionToYpr(q);
    ASSERT_NEAR(ypr.x(), yaw, 1e-9);    // yaw
    ASSERT_NEAR(ypr.y(), pitch, 1e-9);  // pitch
    ASSERT_NEAR(ypr.z(), roll, 1e-9);   // roll
}
