#include "module/preintegration/imu_preintegration.h"

#include <cmath>

namespace vins {

ImuPreintegration::ImuPreintegration(const Vec3 &acc_0, const Vec3 &gyr_0,
                                     const Vec3 &linearized_ba, const Vec3 &linearized_bg,
                                     const ImuNoiseParam &noise)
    : m_acc_0(acc_0),
      m_gyr_0(gyr_0),
      m_linearized_acc(acc_0),
      m_linearized_gyr(gyr_0),
      m_linearized_ba(linearized_ba),
      m_linearized_bg(linearized_bg)
{
    const double acc_n2 = noise.m_acc_n * noise.m_acc_n;
    const double gyr_n2 = noise.m_gyr_n * noise.m_gyr_n;
    const double acc_w2 = noise.m_acc_w * noise.m_acc_w;
    const double gyr_w2 = noise.m_gyr_w * noise.m_gyr_w;

    m_noise.block<3, 3>(0, 0) = acc_n2 * Mat3::Identity();
    m_noise.block<3, 3>(3, 3) = gyr_n2 * Mat3::Identity();
    m_noise.block<3, 3>(6, 6) = acc_n2 * Mat3::Identity();
    m_noise.block<3, 3>(9, 9) = gyr_n2 * Mat3::Identity();
    m_noise.block<3, 3>(12, 12) = acc_w2 * Mat3::Identity();
    m_noise.block<3, 3>(15, 15) = gyr_w2 * Mat3::Identity();
}

void ImuPreintegration::pushBack(double dt, const Vec3 &acc, const Vec3 &gyr)
{
    m_dt_buf.push_back(dt);
    m_acc_buf.push_back(acc);
    m_gyr_buf.push_back(gyr);
    propagate(dt, acc, gyr);
}

void ImuPreintegration::repropagate(const Vec3 &linearized_ba, const Vec3 &linearized_bg)
{
    m_sum_dt = 0.0;
    m_acc_0 = m_linearized_acc;
    m_gyr_0 = m_linearized_gyr;
    m_delta_p.setZero();
    m_delta_q.setIdentity();
    m_delta_v.setZero();
    m_linearized_ba = linearized_ba;
    m_linearized_bg = linearized_bg;
    m_jacobian.setIdentity();
    m_covariance.setZero();
    for (size_t i = 0; i < m_dt_buf.size(); ++i)
    {
        propagate(m_dt_buf[i], m_acc_buf[i], m_gyr_buf[i]);
    }
}

void ImuPreintegration::propagate(double dt, const Vec3 &acc_1, const Vec3 &gyr_1)
{
    Vec3 result_delta_p;
    Eigen::Quaterniond result_delta_q;
    Vec3 result_delta_v;

    midpointIntegration(dt, m_acc_0, m_gyr_0, acc_1, gyr_1,
                        m_delta_p, m_delta_q, m_delta_v,
                        m_linearized_ba, m_linearized_bg,
                        result_delta_p, result_delta_q, result_delta_v,
                        true);

    m_delta_p = result_delta_p;
    m_delta_q = result_delta_q;
    m_delta_v = result_delta_v;
    m_delta_q.normalize();
    m_sum_dt += dt;
    m_acc_0 = acc_1;
    m_gyr_0 = gyr_1;
}

void ImuPreintegration::midpointIntegration(double dt,
                                            const Vec3 &acc_0, const Vec3 &gyr_0,
                                            const Vec3 &acc_1, const Vec3 &gyr_1,
                                            const Vec3 &delta_p, const Eigen::Quaterniond &delta_q, const Vec3 &delta_v,
                                            const Vec3 &linearized_ba, const Vec3 &linearized_bg,
                                            Vec3 &result_delta_p, Eigen::Quaterniond &result_delta_q, Vec3 &result_delta_v,
                                            bool update_jacobian)
{
    // 中值积分：先更新姿态，再用首尾加速度均值积分速度和位置
    const Vec3 un_acc_0 = delta_q * (acc_0 - linearized_ba);
    const Vec3 un_gyr = 0.5 * (gyr_0 + gyr_1) - linearized_bg;
    result_delta_q = delta_q * Eigen::Quaterniond(1.0, un_gyr(0) * dt / 2.0, un_gyr(1) * dt / 2.0, un_gyr(2) * dt / 2.0);
    const Vec3 un_acc_1 = result_delta_q * (acc_1 - linearized_ba);
    const Vec3 un_acc = 0.5 * (un_acc_0 + un_acc_1);
    result_delta_p = delta_p + delta_v * dt + 0.5 * un_acc * dt * dt;
    result_delta_v = delta_v + un_acc * dt;

    if (update_jacobian)
    {
        const Vec3 w_x = 0.5 * (gyr_0 + gyr_1) - linearized_bg;
        const Vec3 a_0_x = acc_0 - linearized_ba;
        const Vec3 a_1_x = acc_1 - linearized_ba;

        const Mat3 Rwx = skewSymmetric(w_x);
        const Mat3 Ra0x = skewSymmetric(a_0_x);
        const Mat3 Ra1x = skewSymmetric(a_1_x);

        const Mat3 R0 = delta_q.toRotationMatrix();
        const Mat3 R1 = result_delta_q.toRotationMatrix();
        const Mat3 I3 = Mat3::Identity();

        Jac15 F = Jac15::Zero();
        F.block<3, 3>(0, 0) = I3;
        F.block<3, 3>(0, 3) = -0.25 * R0 * Ra0x * dt * dt +
                              -0.25 * R1 * Ra1x * (I3 - Rwx * dt) * dt * dt;
        F.block<3, 3>(0, 6) = I3 * dt;
        F.block<3, 3>(0, 9) = -0.25 * (R0 + R1) * dt * dt;
        F.block<3, 3>(0, 12) = -0.25 * R1 * Ra1x * dt * dt * (-dt);
        F.block<3, 3>(3, 3) = I3 - Rwx * dt;
        F.block<3, 3>(3, 12) = -I3 * dt;
        F.block<3, 3>(6, 3) = -0.5 * R0 * Ra0x * dt +
                              -0.5 * R1 * Ra1x * (I3 - Rwx * dt) * dt;
        F.block<3, 3>(6, 6) = I3;
        F.block<3, 3>(6, 9) = -0.5 * (R0 + R1) * dt;
        F.block<3, 3>(6, 12) = -0.5 * R1 * Ra1x * dt * (-dt);
        F.block<3, 3>(9, 9) = I3;
        F.block<3, 3>(12, 12) = I3;

        Eigen::Matrix<double, SIZE, NOISE_SIZE> V = Eigen::Matrix<double, SIZE, NOISE_SIZE>::Zero();
        V.block<3, 3>(0, 0) = 0.25 * R0 * dt * dt;
        V.block<3, 3>(0, 3) = 0.25 * -R1 * Ra1x * dt * dt * 0.5 * dt;
        V.block<3, 3>(0, 6) = 0.25 * R1 * dt * dt;
        V.block<3, 3>(0, 9) = V.block<3, 3>(0, 3);
        V.block<3, 3>(3, 3) = 0.5 * I3 * dt;
        V.block<3, 3>(3, 9) = 0.5 * I3 * dt;
        V.block<3, 3>(6, 0) = 0.5 * R0 * dt;
        V.block<3, 3>(6, 3) = 0.5 * -R1 * Ra1x * dt * 0.5 * dt;
        V.block<3, 3>(6, 6) = 0.5 * R1 * dt;
        V.block<3, 3>(6, 9) = V.block<3, 3>(6, 3);
        V.block<3, 3>(9, 12) = I3 * dt;
        V.block<3, 3>(12, 15) = I3 * dt;

        m_jacobian = F * m_jacobian;
        m_covariance = F * m_covariance * F.transpose() + V * m_noise * V.transpose();
    }
}

ImuPreintegration::Cov15 ImuPreintegration::sqrtInformation() const
{
    if (m_covariance.isZero(1e-12))
    {
        return Cov15::Identity();
    }
    const Cov15 info = m_covariance.inverse();
    if (!info.allFinite())
    {
        return Cov15::Identity();
    }
    Eigen::LLT<Cov15> llt(info);
    if (llt.info() != Eigen::Success)
    {
        return Cov15::Identity();
    }
    return llt.matrixL().transpose();
}

void ImuPreintegration::correctedDeltas(const Vec3 &ba, const Vec3 &bg,
                                        Vec3 &delta_p, Eigen::Quaterniond &delta_q, Vec3 &delta_v) const
{
    const Mat3 dp_dba = m_jacobian.block<3, 3>(O_P, O_BA);
    const Mat3 dp_dbg = m_jacobian.block<3, 3>(O_P, O_BG);
    const Mat3 dq_dbg = m_jacobian.block<3, 3>(O_R, O_BG);
    const Mat3 dv_dba = m_jacobian.block<3, 3>(O_V, O_BA);
    const Mat3 dv_dbg = m_jacobian.block<3, 3>(O_V, O_BG);

    const Vec3 dba = ba - m_linearized_ba;
    const Vec3 dbg = bg - m_linearized_bg;

    delta_p = m_delta_p + dp_dba * dba + dp_dbg * dbg;
    delta_q = m_delta_q * vins::deltaQ(dq_dbg * dbg);
    delta_v = m_delta_v + dv_dba * dba + dv_dbg * dbg;
}

ImuPreintegration::Res15 ImuPreintegration::evaluate(const Vec3 &Pi, const Eigen::Quaterniond &Qi, const Vec3 &Vi,
                                                     const Vec3 &Bai, const Vec3 &Bgi,
                                                     const Vec3 &Pj, const Eigen::Quaterniond &Qj, const Vec3 &Vj,
                                                     const Vec3 &Baj, const Vec3 &Bgj,
                                                     const Vec3 &gravity) const
{
    Vec3 corrected_delta_p;
    Eigen::Quaterniond corrected_delta_q;
    Vec3 corrected_delta_v;
    correctedDeltas(Bai, Bgi, corrected_delta_p, corrected_delta_q, corrected_delta_v);

    Res15 residuals;
    residuals.head<3>() = Qi.inverse() * (0.5 * gravity * m_sum_dt * m_sum_dt + Pj - Pi - Vi * m_sum_dt) - corrected_delta_p;
    residuals.segment<3>(O_R) = 2.0 * (corrected_delta_q.inverse() * (Qi.inverse() * Qj)).vec();
    residuals.segment<3>(O_V) = Qi.inverse() * (gravity * m_sum_dt + Vj - Vi) - corrected_delta_v;
    residuals.segment<3>(O_BA) = Baj - Bai;
    residuals.segment<3>(O_BG) = Bgj - Bgi;
    return residuals;
}


void ImuPreintegration::append(const ImuPreintegration &other)
{
    m_dt_buf.insert(m_dt_buf.end(), other.m_dt_buf.begin(), other.m_dt_buf.end());
    m_acc_buf.insert(m_acc_buf.end(), other.m_acc_buf.begin(), other.m_acc_buf.end());
    m_gyr_buf.insert(m_gyr_buf.end(), other.m_gyr_buf.begin(), other.m_gyr_buf.end());
    repropagate(m_linearized_ba, m_linearized_bg);
}

}  // namespace vins
