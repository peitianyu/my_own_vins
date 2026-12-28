#include "module/estimator/factor/inverse_depth_factor.h"

#include <cmath>

namespace vins {

InverseDepthFactor::InverseDepthFactor(const CameraModel *cam_obs,
                                       const Pose3D &T_b_c_host,
                                       const Pose3D &T_b_c_obs,
                                       const Vec3 &host_norm_h,
                                       const Vec2 &obs_uv,
                                       double sigma_px)
    : m_cam_obs(cam_obs),
      m_T_b_c_host(T_b_c_host),
      m_T_b_c_obs(T_b_c_obs),
      m_host_norm_h(host_norm_h),
      m_obs_uv(obs_uv),
      m_sigma(sigma_px > 1e-6 ? sigma_px : 1.5)
{
}

void InverseDepthFactor::setRightObservation(const CameraModel *cam_right,
                                             const Pose3D &T_b_c_right,
                                             const Vec2 &obs_uv_right)
{
    m_has_right = (cam_right != nullptr);
    m_cam_right = cam_right;
    m_T_b_c_right = T_b_c_right;
    m_obs_uv_right = obs_uv_right;
}

bool InverseDepthFactor::evaluate(const std::vector<const void *> &params,
                                  Eigen::VectorXd &residuals,
                                  std::vector<Eigen::MatrixXd> &jacobians) const
{
    if (m_cam_obs == nullptr || params.size() < 3)
    {
        return false;
    }
    const Pose3D &Ti = *static_cast<const Pose3D *>(params[0]);  // T_w_b_i
    const Pose3D &Tj = *static_cast<const Pose3D *>(params[1]);  // T_w_b_j
    const double rho = *static_cast<const double *>(params[2]);

    if (!(rho > 1e-8) || !std::isfinite(rho))
    {
        return false;
    }

    // 公共中间量（左右目共用）
    const Mat3 Ri = Ti.R();
    const Vec3 ti = Ti.t();
    const Mat3 Rj = Tj.R();
    const Vec3 tj = Tj.t();
    const Mat3 RjT = Rj.transpose();
    const Mat3 R_bc_host = m_T_b_c_host.R();
    const Vec3 P_c_i = m_host_norm_h / rho;
    const Vec3 P_b_i = R_bc_host * P_c_i + m_T_b_c_host.t();
    const Vec3 P_w = Ri * P_b_i + ti;
    const Vec3 P_b_j = RjT * (P_w - tj);
    const Vec3 dPw_drho = -Ri * R_bc_host * m_host_norm_h / (rho * rho);
    const Mat3 skewPbi = skewSymmetric(P_b_i);
    const Mat3 skewPbj = skewSymmetric(P_b_j);
    const double inv_rho2 = 1.0 / (rho * rho);

    const int rows = numResiduals();
    residuals.resize(rows);
    jacobians.resize(3);
    jacobians[0].resize(rows, 6);
    jacobians[1].resize(rows, 6);
    jacobians[2].resize(rows, 1);

    const double inv_sigma = 1.0 / m_sigma;
    const Eigen::Matrix<double, 3, 1> dPw_drho_v = -Ri * R_bc_host * m_host_norm_h * inv_rho2;

    auto evalOne = [&](const CameraModel *cam, const Pose3D &T_b_c_obs, const Vec2 &obs_uv, int off) -> bool {
        const Mat3 R_bc_obs = T_b_c_obs.R();
        const Mat3 R_wcj = Rj * R_bc_obs;
        const Vec3 t_wcj = Rj * T_b_c_obs.t() + tj;
        const Mat3 dPc_dPw = R_wcj.transpose();
        const Vec3 P_c = dPc_dPw * (P_w - t_wcj);
        Vec2 uv;
        Eigen::Matrix<double, 2, 3> Jpi;
        if (!cam->spaceToPlaneJacobian(P_c, uv, Jpi))
        {
            return false;
        }
        residuals.segment<2>(off) = (uv - obs_uv) * inv_sigma;

        const Mat3 R_bc_obs_T = R_bc_obs.transpose();
        // pose_i
        const Eigen::Matrix<double, 2, 3> Jpi_dPc = Jpi * dPc_dPw;
        jacobians[0].block<2, 3>(off, 0) = Jpi_dPc * inv_sigma;
        jacobians[0].block<2, 3>(off, 3) =
            (-Jpi_dPc * Ri * skewPbi) * inv_sigma;
        // pose_j
        jacobians[1].block<2, 3>(off, 0) =
            (-Jpi * R_bc_obs_T * RjT) * inv_sigma;
        jacobians[1].block<2, 3>(off, 3) =
            (Jpi * R_bc_obs_T * skewPbj) * inv_sigma;
        // rho
        jacobians[2].block<2, 1>(off, 0) =
            (Jpi_dPc * dPw_drho_v) * inv_sigma;
        return true;
    };

    if (!evalOne(m_cam_obs, m_T_b_c_obs, m_obs_uv, 0))
    {
        return false;
    }
    if (m_has_right)
    {
        if (m_cam_right == nullptr || !evalOne(m_cam_right, m_T_b_c_right, m_obs_uv_right, 2))
        {
            return false;
        }
    }
    return true;
}

}  // namespace vins
