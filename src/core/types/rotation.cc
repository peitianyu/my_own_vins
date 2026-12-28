#include "types/rotation.h"

#include <cmath>

namespace vins {

Mat3 skewSymmetric(const Vec3 &v)
{
    Mat3 m;
    m <<     0.0, -v.z(),  v.y(),
          v.z(),    0.0, -v.x(),
         -v.y(),  v.x(),    0.0;
    return m;
}

Eigen::Quaterniond expmap(const Vec3 &theta)
{
    const double angle = theta.norm();
    if (angle < 1e-10)
    {
        return Eigen::Quaterniond(1.0, 0.5 * theta.x(), 0.5 * theta.y(), 0.5 * theta.z()).normalized();
    }
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, theta / angle));
}

Vec3 logmap(const Eigen::Quaterniond &q_in)
{
    Eigen::Quaterniond q = q_in.normalized();
    if (q.w() < 0.0)
    {
        q.coeffs() *= -1.0;
    }
    const Vec3 v = q.vec();
    const double n = v.norm();
    if (n < 1e-10)
    {
        return 2.0 * v;
    }
    const double angle = 2.0 * std::atan2(n, q.w());
    return v * (angle / n);
}

Eigen::Quaterniond deltaQ(const Vec3 &theta)
{
    return expmap(theta);
}

Vec3 quaternionToYpr(const Eigen::Quaterniond &q)
{
    const Mat3 R = q.toRotationMatrix();
    return R.eulerAngles(2, 1, 0);  // yaw, pitch, roll
}

Eigen::Quaterniond yprToQuaternion(double yaw, double pitch, double roll)
{
    return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Vec3::UnitZ()) *
                              Eigen::AngleAxisd(pitch, Vec3::UnitY()) *
                              Eigen::AngleAxisd(roll, Vec3::UnitX()));
}

Eigen::Quaterniond positify(const Eigen::Quaterniond &q)
{
    if (q.w() < 0.0)
    {
        return Eigen::Quaterniond(-q.w(), -q.x(), -q.y(), -q.z());
    }
    return q;
}

Eigen::Matrix4d Qleft(const Eigen::Quaterniond &q_in)
{
    const Eigen::Quaterniond q = positify(q_in);
    Eigen::Matrix4d ans;
    ans(0, 0) = q.w();
    ans.block<1, 3>(0, 1) = -q.vec().transpose();
    ans.block<3, 1>(1, 0) = q.vec();
    ans.block<3, 3>(1, 1) = q.w() * Mat3::Identity() + skewSymmetric(q.vec());
    return ans;
}

Eigen::Matrix4d Qright(const Eigen::Quaterniond &q_in)
{
    const Eigen::Quaterniond q = positify(q_in);
    Eigen::Matrix4d ans;
    ans(0, 0) = q.w();
    ans.block<1, 3>(0, 1) = -q.vec().transpose();
    ans.block<3, 1>(1, 0) = q.vec();
    ans.block<3, 3>(1, 1) = q.w() * Mat3::Identity() - skewSymmetric(q.vec());
    return ans;
}

Eigen::Quaterniond quatMultiply(const Eigen::Quaterniond &q1, const Eigen::Quaterniond &q2)
{
    const Eigen::Vector4d v2(q2.w(), q2.x(), q2.y(), q2.z());
    const Eigen::Vector4d v = Qleft(q1) * v2;
    return Eigen::Quaterniond(v(0), v(1), v(2), v(3));
}

Mat3 gravityToRotation(const Vec3 &g)
{
    const Vec3 ng1 = g.normalized();
    const Vec3 ng2(0.0, 0.0, 1.0);
    Mat3 R0 = Eigen::Quaterniond::FromTwoVectors(ng1, ng2).toRotationMatrix();
    const double yaw = quaternionToYpr(Eigen::Quaterniond(R0)).x();
    R0 = yprToQuaternion(-yaw, 0.0, 0.0).toRotationMatrix() * R0;
    return R0;
}

}  // namespace vins
