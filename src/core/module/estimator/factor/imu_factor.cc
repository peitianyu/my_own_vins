#include "module/estimator/factor/imu_factor.h"

namespace vins {

ImuFactor::ImuFactor(const ImuPreintegration *preint, const Vec3 &gravity,
                     const Eigen::Matrix<double, 15, 15> &sqrt_info)
    : m_preint(preint), m_gravity(gravity), m_sqrt_info(sqrt_info)
{
}

bool ImuFactor::evaluate(const std::vector<const void *> &params,
                         Eigen::VectorXd &residuals,
                         std::vector<Eigen::MatrixXd> &jacobians) const
{
    if (m_preint == nullptr || params.size() < 4)
    {
        return false;
    }
    const Pose3D &Ti = *static_cast<const Pose3D *>(params[0]);
    const SpeedBias &Si = *static_cast<const SpeedBias *>(params[1]);
    const Pose3D &Tj = *static_cast<const Pose3D *>(params[2]);
    const SpeedBias &Sj = *static_cast<const SpeedBias *>(params[3]);

    const Vec3 &Pi = Ti.t();
    const Eigen::Quaterniond &Qi = Ti.q();
    const Vec3 &Pj = Tj.t();
    const Eigen::Quaterniond &Qj = Tj.q();

    const auto res15 = m_preint->evaluate(Pi, Qi, Si.m_v, Si.m_ba, Si.m_bg,
                                         Pj, Qj, Sj.m_v, Sj.m_ba, Sj.m_bg, m_gravity);
    residuals = m_sqrt_info * res15;

    const double dt = m_preint->sumDt();
    const auto &jac = m_preint->jacobian();
    const Mat3 dp_dba = jac.block<3, 3>(ImuPreintegration::O_P, ImuPreintegration::O_BA);
    const Mat3 dp_dbg = jac.block<3, 3>(ImuPreintegration::O_P, ImuPreintegration::O_BG);
    const Mat3 dq_dbg = jac.block<3, 3>(ImuPreintegration::O_R, ImuPreintegration::O_BG);
    const Mat3 dv_dba = jac.block<3, 3>(ImuPreintegration::O_V, ImuPreintegration::O_BA);
    const Mat3 dv_dbg = jac.block<3, 3>(ImuPreintegration::O_V, ImuPreintegration::O_BG);

    const Eigen::Quaterniond dq = m_preint->deltaQ();
    const Eigen::Quaterniond corrected_dq =
        dq * vins::deltaQ(dq_dbg * (Si.m_bg - m_preint->linearizedBg()));

    const Mat3 RiT = Qi.inverse().toRotationMatrix();
    const Mat3 I3 = Mat3::Identity();

    jacobians.resize(4);
    jacobians[0].resize(15, 6);
    jacobians[1].resize(15, 9);
    jacobians[2].resize(15, 6);
    jacobians[3].resize(15, 9);

    // ---- pose_i (15 x 6): [dp, dtheta] ----
    {
        Eigen::MatrixXd &J = jacobians[0];
        J.setZero();
        J.block<3, 3>(ImuPreintegration::O_P, 0) = -RiT;
        J.block<3, 3>(ImuPreintegration::O_P, 3) =
            skewSymmetric(Qi.inverse() * (0.5 * m_gravity * dt * dt + Pj - Pi - Si.m_v * dt));
        J.block<3, 3>(ImuPreintegration::O_R, 3) =
            -(Qleft(Qj.inverse() * Qi) * Qright(corrected_dq)).bottomRightCorner<3, 3>();
        J.block<3, 3>(ImuPreintegration::O_V, 3) =
            skewSymmetric(Qi.inverse() * (m_gravity * dt + Sj.m_v - Si.m_v));
        J = m_sqrt_info * J;
    }

    // ---- speedbias_i (15 x 9): [dv, dba, dbg] ----
    {
        Eigen::MatrixXd &J = jacobians[1];
        J.setZero();
        J.block<3, 3>(ImuPreintegration::O_P, 0) = -RiT * dt;
        J.block<3, 3>(ImuPreintegration::O_P, 3) = -dp_dba;
        J.block<3, 3>(ImuPreintegration::O_P, 6) = -dp_dbg;
        J.block<3, 3>(ImuPreintegration::O_R, 6) =
            -Qleft(Qj.inverse() * Qi * dq).bottomRightCorner<3, 3>() * dq_dbg;
        J.block<3, 3>(ImuPreintegration::O_V, 0) = -RiT;
        J.block<3, 3>(ImuPreintegration::O_V, 3) = -dv_dba;
        J.block<3, 3>(ImuPreintegration::O_V, 6) = -dv_dbg;
        J.block<3, 3>(ImuPreintegration::O_BA, 3) = -I3;
        J.block<3, 3>(ImuPreintegration::O_BG, 6) = -I3;
        J = m_sqrt_info * J;
    }

    // ---- pose_j (15 x 6) ----
    {
        Eigen::MatrixXd &J = jacobians[2];
        J.setZero();
        J.block<3, 3>(ImuPreintegration::O_P, 0) = RiT;
        J.block<3, 3>(ImuPreintegration::O_R, 3) =
            Qleft(corrected_dq.inverse() * Qi.inverse() * Qj).bottomRightCorner<3, 3>();
        J = m_sqrt_info * J;
    }

    // ---- speedbias_j (15 x 9) ----
    {
        Eigen::MatrixXd &J = jacobians[3];
        J.setZero();
        J.block<3, 3>(ImuPreintegration::O_V, 0) = RiT;
        J.block<3, 3>(ImuPreintegration::O_BA, 3) = I3;
        J.block<3, 3>(ImuPreintegration::O_BG, 6) = I3;
        J = m_sqrt_info * J;
    }

    return true;
}

}  // namespace vins
