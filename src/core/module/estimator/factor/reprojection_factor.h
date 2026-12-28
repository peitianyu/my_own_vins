#ifndef __VINS_MODULE_ESTIMATOR_FACTOR_REPROJECTION_FACTOR_H__
#define __VINS_MODULE_ESTIMATOR_FACTOR_REPROJECTION_FACTOR_H__

// 重投影因子（3D 点 + 相机位姿）：
//   残差 r = π(T_wc^{-1} · p_w) - obs  (2 维)
//   变量：pose (Pose3D, T_wc 相机在世界系位姿, 6 维切线 [dp, dtheta])
//         point (Point3D, 世界系 3D 点, 3 维)

#include "module/camera/camera_model.h"
#include "module/optimizer/optimizer.h"
#include "types/point3d.h"
#include "types/pose3d.h"
#include "types/rotation.h"

namespace vins {

class ReprojectionFactor : public ResidualBlock {
  public:
    ReprojectionFactor(const CameraModel *camera, const Vec2 &obs);

    int numResiduals() const override { return 2; }

    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override;

  private:
    const CameraModel *m_camera = nullptr;
    Vec2 m_obs = Vec2::Zero();
};

}  // namespace vins

#endif  // __VINS_MODULE_ESTIMATOR_FACTOR_REPROJECTION_FACTOR_H__
