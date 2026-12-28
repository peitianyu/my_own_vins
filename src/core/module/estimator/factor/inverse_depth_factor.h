#ifndef __VINS_MODULE_ESTIMATOR_FACTOR_INVERSE_DEPTH_FACTOR_H__
#define __VINS_MODULE_ESTIMATOR_FACTOR_INVERSE_DEPTH_FACTOR_H__

// 逆深度重投影因子（像素残差，除以 sigma）：
//   变量：pose_i (Pose3D*, T_w_b, 6 维), pose_j (Pose3D*, T_w_b, 6 维), inv_depth (double*, 1 维)
//   主机位 i：特征首次观测帧；host_norm_h = (obs0.m_norm.x, obs0.m_norm.y, 1)（主机位 cam0 系）
//     P_cam_i = host_norm_h / rho
//     P_b_i   = T_b_c_host * P_cam_i
//     P_w     = T_w_b_i * P_b_i
//     P_c_j   = (T_w_b_j * T_b_c_obs)^{-1} * P_w
//     r       = (π(P_c_j) - obs_uv) / sigma
//   可选追加右目观测（同一特征同一帧）：residual 变 4 维（左 2 + 右 2），共用 host/位姿计算
//   当 j == i 时（同一帧的左右目约束），传同一个 pose 变量即可。

#include "module/camera/camera_model.h"
#include "module/optimizer/optimizer.h"
#include "types/pose3d.h"

namespace vins {

class InverseDepthFactor : public ResidualBlock {
  public:
    InverseDepthFactor(const CameraModel *cam_obs,
                       const Pose3D &T_b_c_host,
                       const Pose3D &T_b_c_obs,
                       const Vec3 &host_norm_h,
                       const Vec2 &obs_uv,
                       double sigma_px = 1.5);

    // 追加右目观测（可选）：残差变 4 维
    void setRightObservation(const CameraModel *cam_right,
                             const Pose3D &T_b_c_right,
                             const Vec2 &obs_uv_right);

    int numResiduals() const override { return m_has_right ? 4 : 2; }

    bool hasRight() const { return m_has_right; }

    bool evaluate(const std::vector<const void *> &params,
                  Eigen::VectorXd &residuals,
                  std::vector<Eigen::MatrixXd> &jacobians) const override;

  private:
    const CameraModel *m_cam_obs = nullptr;
    Pose3D m_T_b_c_host;
    Pose3D m_T_b_c_obs;
    Vec3 m_host_norm_h = Vec3(0.0, 0.0, 1.0);
    Vec2 m_obs_uv = Vec2::Zero();
    double m_sigma = 1.5;

    bool m_has_right = false;
    const CameraModel *m_cam_right = nullptr;
    Pose3D m_T_b_c_right;
    Vec2 m_obs_uv_right = Vec2::Zero();
};

}  // namespace vins

#endif  // __VINS_MODULE_ESTIMATOR_FACTOR_INVERSE_DEPTH_FACTOR_H__
