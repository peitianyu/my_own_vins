#ifndef __VINS_MODULE_ESTIMATOR_FACTOR_PRIOR_FACTOR_H__
#define __VINS_MODULE_ESTIMATOR_FACTOR_PRIOR_FACTOR_H__

// 边缘化先验因子：
//   - 先验只作用于滑窗里被保留的位姿/速度偏置（不含特征逆深度，与 VINS 一致）
//   - 变量顺序：槽位 s 对应 [pose_s (6), speedbias_s (9)]，共 num_slots*15 维
//   - 二次代价：0.5 * dx^T H dx + b^T dx  ->  残差 r = E * dx + c
//       H = V Λ V^T，E 行 = sqrt(λ) v^T，c 行 = (v^T b)/sqrt(λ)
//       dx[s*15..+6)  = pose_s ⊟ pose_ref_s  (Pose3D::boxMinus)
//       dx[s*15+6..+15) = sb_s ⊟ sb_ref_s    (SpeedBias::boxMinus)

#include <vector>

#include "module/optimizer/optimizer.h"
#include "types/pose3d.h"
#include "types/speed_bias.h"

namespace vins {

struct PriorData {
    int m_num_slots = 0;
    std::vector<Pose3D> m_pose_ref;
    std::vector<SpeedBias> m_sb_ref;
    // prior 变量对应的窗口槽位（长度 = m_num_slots；为空视为 0..m_num_slots-1）
    // SECOND_NEW 丢次新帧后，prior 可能不含某个槽位（如被丢弃的 slot W-1）
    std::vector<int> m_slot_indices;
    Eigen::MatrixXd m_E;  // legacy 残差形式：rank x (num_slots*15)（单测/兼容）
    Eigen::VectorXd m_c;  // legacy 残差形式：rank
    // 二次型形式（VINS 风格）：cost += 0.5 dx^T m_Hq dx + m_gq^T dx + m_const
    Eigen::MatrixXd m_Hq;  // (num_slots*15) x (num_slots*15)
    Eigen::VectorXd m_gq;  // num_slots*15
    double m_const = 0.0;
    int m_quad_rank = 0;

    int totalDim() const { return m_num_slots * 15; }
    int rank() const
    {
        return m_quad_rank > 0 ? m_quad_rank : static_cast<int>(m_E.rows());
    }
};

class PriorFactor : public ResidualBlock {
  public:
    explicit PriorFactor(const PriorData *prior) : m_prior(prior) {}

    int numResiduals() const override { return m_prior ? m_prior->rank() : 0; }

    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override;

  private:
    const PriorData *m_prior = nullptr;
};

// 4 自由度规范锚定因子（作用于某一帧位姿）：固定 world 系平移 3 + 偏航 1
//   residual = w * [ p - p_ref (3);  wrap(yaw(R) - yaw_ref) (1) ]
//   用于替代“固定 pose 变量 6 自由度”：让该帧 roll/pitch 仍可被 IMU 重力调整，
//   同时消除平移+偏航规范自由度，避免边缘化时固定位姿产生非零梯度项
class GaugePriorFactor : public ResidualBlock {
  public:
    GaugePriorFactor(const Pose3D &pose_ref, double weight);

    int numResiduals() const override { return 4; }

    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override;

  private:
    Vec3 m_p_ref = Vec3::Zero();
    double m_yaw_ref = 0.0;
    double m_w = 1.0;
};

}  // namespace vins

#endif  // __VINS_MODULE_ESTIMATOR_FACTOR_PRIOR_FACTOR_H__
