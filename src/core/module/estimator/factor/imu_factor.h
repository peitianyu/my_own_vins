#ifndef __VINS_MODULE_ESTIMATOR_FACTOR_IMU_FACTOR_H__
#define __VINS_MODULE_ESTIMATOR_FACTOR_IMU_FACTOR_H__

// IMU 预积分因子（15 维残差）：
//   变量：pose_i (Pose3D, 6), speedbias_i (SpeedBias, 9),
//         pose_j (Pose3D, 6), speedbias_j (SpeedBias, 9)
//   残差：sqrt_info * ImuPreintegration::evaluate(...)
//   雅可比：解析式（与 VINS-Fusion imu_factor.h 同一套公式），乘以 sqrt_info

#include "module/optimizer/optimizer.h"
#include "module/preintegration/imu_preintegration.h"
#include "types/pose3d.h"
#include "types/speed_bias.h"

namespace vins {

class ImuFactor : public ResidualBlock {
  public:
    ImuFactor(const ImuPreintegration *preint, const Vec3 &gravity,
              const Eigen::Matrix<double, 15, 15> &sqrt_info);

    int numResiduals() const override { return 15; }

    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override;

  private:
    const ImuPreintegration *m_preint = nullptr;
    Vec3 m_gravity = Vec3::Zero();
    Eigen::Matrix<double, 15, 15> m_sqrt_info = Eigen::Matrix<double, 15, 15>::Identity();
};

}  // namespace vins

#endif  // __VINS_MODULE_ESTIMATOR_FACTOR_IMU_FACTOR_H__
