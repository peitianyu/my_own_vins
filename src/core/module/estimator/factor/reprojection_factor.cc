#include "module/estimator/factor/reprojection_factor.h"

namespace vins {

ReprojectionFactor::ReprojectionFactor(const CameraModel *camera, const Vec2 &obs)
    : m_camera(camera), m_obs(obs)
{
}

bool ReprojectionFactor::evaluate(const std::vector<const void *> &params,
                                  Eigen::VectorXd &residuals,
                                  std::vector<Eigen::MatrixXd> &jacobians) const
{
    if (m_camera == nullptr || params.size() < 2)
    {
        return false;
    }
    const Pose3D &pose = *static_cast<const Pose3D *>(params[0]);  // T_w_c
    const Point3D &pw = *static_cast<const Point3D *>(params[1]);

    const Mat3 R = pose.R();
    const Vec3 pc = R.transpose() * (pw.vec() - pose.t());  // 相机系点

    Vec2 uv;
    Eigen::Matrix<double, 2, 3> Jpi;  // d(uv)/d(pc)
    if (!m_camera->spaceToPlaneJacobian(pc, uv, Jpi))
    {
        return false;
    }

    residuals = uv - m_obs;

    jacobians.resize(2);
    jacobians[0].resize(2, 6);
    jacobians[1].resize(2, 3);

    // 对位姿 [dp, dtheta]（Pose3D::boxPlus: p' = p + dp, R' = R * exp(dtheta)）：
    //   pc' = exp(-dtheta) * R^T * (pw - p - dp)
    //   d(pc)/d(dp)    = -R^T
    //   d(pc)/d(dtheta)= skew(pc)
    jacobians[0].leftCols<3>() = -Jpi * R.transpose();
    jacobians[0].rightCols<3>() = Jpi * skewSymmetric(pc);

    // 对 3D 点：d(pc)/d(pw) = R^T
    jacobians[1] = Jpi * R.transpose();
    return true;
}

}  // namespace vins
