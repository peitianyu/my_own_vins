#ifndef __VINS_MODULE_PREINTEGRATION_IMU_PREINTEGRATION_H__
#define __VINS_MODULE_PREINTEGRATION_IMU_PREINTEGRATION_H__

// IMU 预积分（中值积分 + 协方差 + 对 bias 的雅可比 + 重线性化）
// 状态顺序（15 维）：[ P(0..2), R(3..5), V(6..8), Ba(9..11), Bg(12..14) ]
// 噪声顺序（18 维）：
//   [ n_a0(0..2), n_g0(3..5), n_a1(6..8), n_g1(9..11), n_ba(12..14), n_bg(15..17) ]
// 与 VINS-Fusion 的中值积分离散化一致（便于和参考实现对拍）。

#include <vector>

#include "types/rotation.h"

namespace vins {

struct ImuNoiseParam {
    double m_acc_n = 0.1;     // 加速度计测量噪声标准差
    double m_gyr_n = 0.01;    // 陀螺仪测量噪声标准差
    double m_acc_w = 0.001;   // 加速度计 bias 随机游走
    double m_gyr_w = 0.0001;  // 陀螺仪 bias 随机游走
};

class ImuPreintegration {
  public:
    static constexpr int SIZE = 15;
    static constexpr int O_P = 0;
    static constexpr int O_R = 3;
    static constexpr int O_V = 6;
    static constexpr int O_BA = 9;
    static constexpr int O_BG = 12;
    static constexpr int NOISE_SIZE = 18;

    using Jac15 = Eigen::Matrix<double, SIZE, SIZE>;
    using Cov15 = Eigen::Matrix<double, SIZE, SIZE>;
    using Res15 = Eigen::Matrix<double, SIZE, 1>;

    ImuPreintegration(const Vec3 &acc_0, const Vec3 &gyr_0,
                      const Vec3 &linearized_ba, const Vec3 &linearized_bg,
                      const ImuNoiseParam &noise = ImuNoiseParam());

    // 追加一段 IMU 采样（dt 为与上一样本的时间间隔）
    void pushBack(double dt, const Vec3 &acc, const Vec3 &gyr);

    // 用新的 bias 重新积分（利用保存的采样）
    void repropagate(const Vec3 &linearized_ba, const Vec3 &linearized_bg);

    // 追加另一段预积分的采样并按其线性化 bias 重新积分（NONKEY 丢次新帧时合并相邻两段 IMU 边）
    void append(const ImuPreintegration &other);

    // IMU 残差（15 维）
    Res15 evaluate(const Vec3 &Pi, const Eigen::Quaterniond &Qi, const Vec3 &Vi,
                   const Vec3 &Bai, const Vec3 &Bgi,
                   const Vec3 &Pj, const Eigen::Quaterniond &Qj, const Vec3 &Vj,
                   const Vec3 &Baj, const Vec3 &Bgj,
                   const Vec3 &gravity) const;

    // 用当前线性化 bias 的一阶雅可比，把预积分量修正到新的 (ba, bg)
    void correctedDeltas(const Vec3 &ba, const Vec3 &bg,
                         Vec3 &delta_p, Eigen::Quaterniond &delta_q, Vec3 &delta_v) const;

    double sumDt() const { return m_sum_dt; }
    const Vec3 &deltaP() const { return m_delta_p; }
    const Eigen::Quaterniond &deltaQ() const { return m_delta_q; }
    const Vec3 &deltaV() const { return m_delta_v; }
    const Jac15 &jacobian() const { return m_jacobian; }
    const Cov15 &covariance() const { return m_covariance; }
    // 信息矩阵的平方根（残差白化用）：协方差为零或不可逆（数值奇异）时返回单位阵
    Cov15 sqrtInformation() const;
    const Vec3 &linearizedBa() const { return m_linearized_ba; }
    const Vec3 &linearizedBg() const { return m_linearized_bg; }
    int numSamples() const { return static_cast<int>(m_dt_buf.size()); }
    bool empty() const { return m_dt_buf.empty(); }

  private:
    void propagate(double dt, const Vec3 &acc_1, const Vec3 &gyr_1);
    void midpointIntegration(double dt,
                             const Vec3 &acc_0, const Vec3 &gyr_0,
                             const Vec3 &acc_1, const Vec3 &gyr_1,
                             const Vec3 &delta_p, const Eigen::Quaterniond &delta_q, const Vec3 &delta_v,
                             const Vec3 &linearized_ba, const Vec3 &linearized_bg,
                             Vec3 &result_delta_p, Eigen::Quaterniond &result_delta_q, Vec3 &result_delta_v,
                             bool update_jacobian);

    Vec3 m_acc_0 = Vec3::Zero();
    Vec3 m_gyr_0 = Vec3::Zero();
    Vec3 m_linearized_acc = Vec3::Zero();
    Vec3 m_linearized_gyr = Vec3::Zero();
    Vec3 m_linearized_ba = Vec3::Zero();
    Vec3 m_linearized_bg = Vec3::Zero();

    Jac15 m_jacobian = Jac15::Identity();
    Cov15 m_covariance = Cov15::Zero();
    Eigen::Matrix<double, NOISE_SIZE, NOISE_SIZE> m_noise =
        Eigen::Matrix<double, NOISE_SIZE, NOISE_SIZE>::Zero();

    double m_sum_dt = 0.0;
    Vec3 m_delta_p = Vec3::Zero();
    Eigen::Quaterniond m_delta_q = Eigen::Quaterniond::Identity();
    Vec3 m_delta_v = Vec3::Zero();

    std::vector<double> m_dt_buf;
    std::vector<Vec3> m_acc_buf;
    std::vector<Vec3> m_gyr_buf;
};

}  // namespace vins

#endif  // __VINS_MODULE_PREINTEGRATION_IMU_PREINTEGRATION_H__
