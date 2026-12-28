#include "module/estimator/factor/prior_factor.h"

#include <cmath>

namespace vins {

bool PriorFactor::evaluate(const std::vector<const void *> &params,
                           Eigen::VectorXd &residuals,
                           std::vector<Eigen::MatrixXd> &jacobians) const
{
    if (m_prior == nullptr)
    {
        return false;
    }
    const int W = m_prior->m_num_slots;
    const int rank = m_prior->rank();
    if (static_cast<int>(params.size()) < 2 * W || rank <= 0)
    {
        return false;
    }

    Eigen::VectorXd dx(m_prior->totalDim());
    for (int s = 0; s < W; ++s)
    {
        const Pose3D &pose = *static_cast<const Pose3D *>(params[2 * s]);
        const SpeedBias &sb = *static_cast<const SpeedBias *>(params[2 * s + 1]);
        dx.segment<6>(s * 15) = pose.boxMinus(m_prior->m_pose_ref[s]);
        dx.segment<9>(s * 15 + 6) = sb.boxMinus(m_prior->m_sb_ref[s]);
    }

    residuals.resize(rank);
    residuals.noalias() = m_prior->m_E * dx + m_prior->m_c;

    jacobians.resize(2 * W);
    for (int s = 0; s < W; ++s)
    {
        jacobians[2 * s].resize(rank, 6);
        jacobians[2 * s] = m_prior->m_E.middleCols(s * 15, 6);
        jacobians[2 * s + 1].resize(rank, 9);
        jacobians[2 * s + 1] = m_prior->m_E.middleCols(s * 15 + 6, 9);
    }
    return true;
}

namespace {

double PoseYaw(const Mat3 &R)
{
    return std::atan2(R(1, 0), R(0, 0));
}

double WrapAngle(double a)
{
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

}  // namespace

GaugePriorFactor::GaugePriorFactor(const Pose3D &pose_ref, double weight)
    : m_p_ref(pose_ref.t()), m_yaw_ref(PoseYaw(pose_ref.R())), m_w(weight)
{
}

bool GaugePriorFactor::evaluate(const std::vector<const void *> &params,
                                Eigen::VectorXd &residuals,
                                std::vector<Eigen::MatrixXd> &jacobians) const
{
    if (params.empty())
    {
        return false;
    }
    const Pose3D &pose = *static_cast<const Pose3D *>(params[0]);
    const Mat3 R = pose.R();
    const double yaw = PoseYaw(R);

    residuals.resize(4);
    residuals.head<3>() = m_w * (pose.t() - m_p_ref);
    residuals(3) = m_w * WrapAngle(yaw - m_yaw_ref);

    jacobians.resize(1);
    jacobians[0].resize(4, 6);
    jacobians[0].setZero();
    jacobians[0].block<3, 3>(0, 0) = m_w * Mat3::Identity();
    // d(yaw)/d(dtheta_body)：见推导，令 den = R00^2 + R10^2
    const double den = R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0);
    if (den > 1e-12)
    {
        jacobians[0](3, 1) = m_w * (-R(0, 0) * R(1, 2) + R(1, 0) * R(0, 2)) / den;
        jacobians[0](3, 2) = m_w * (R(0, 0) * R(1, 1) - R(1, 0) * R(0, 1)) / den;
    }
    return true;
}

}  // namespace vins
